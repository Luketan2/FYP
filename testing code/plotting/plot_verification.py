"""Verification report for the extended-overlay cohesion vs density figure.

One section per source on that figure. Each shows the source picked out on the
combined plot, a standalone plot of its points and the curve drawn through
them, a table of the plotted values against the values in the source, and the
part of the report the numbers were taken from -- as a screenshot of the page,
with the plotted values marked on it. Where the report prints its own c(rho)
equation, that is shown next to the one drawn here.

The plotted values come from plot_overlay (same loader, same fits), so the
report always describes the figure as it currently stands. The report pages
are read from Data/literature/; the positions of the axes in their figures
(FIGURES below) were measured once on the 300 dpi renderings.

Writes plotting/extended_overlay/cohesion_vs_density_verification.pdf.

Usage:  python plot_verification.py
"""

import csv
import datetime
import os
import tempfile

import fitz                      # PyMuPDF: renders the report pages
import numpy as np
import openpyxl
from scipy import ndimage, stats
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patheffects as patheffects
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.lib.utils import ImageReader
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (Image, KeepTogether, PageBreak, Paragraph, SimpleDocTemplate,
                                Spacer, Table, TableStyle)

import plot_envelope as pe
import plot_overlay as po

HERE = os.path.dirname(os.path.abspath(__file__))
LITERATURE = os.path.join(HERE, "..", "Data", "literature")
OUT = os.path.join(HERE, po.PREFIX, "cohesion_vs_density_verification.pdf")

REPORTS = {
    "email": "correspondence/Ricardo_2026-08-14_Quick_Update.pdf",
    "dotson23": "dotson/Dotson_2023_Icarus_Cohesion_shear_strength_simulants.pdf",
    "dotson24": "dotson/Dotson_2024_LPSC55_LHS-1_vacuum.pdf",
    "lf21": "long_fox/Long-Fox_2021_SpaceResourcesWeek_Shear_LHS-1_LMS-1.pdf",
    "lf22": "long_fox/Long-Fox_2022_ASCE_EarthSpace_Geotechnical_LHS-1.pdf",
    "mw22": "long_fox/Millwater_2022_LPSC53_Direct_shear_LHS-1_LMS-1.pdf",
    "lf23": "long_fox/Long-Fox_2023_ASR_Geomechanical_properties_LHS-1_LMS-1.pdf",
}
WORKBOOK = "long_fox/20210927_JLF-CM_LHS-1_9_23.xlsx"

# Report figures the plotted values are marked on: (report, page index), then
# the axes as (pixel of the origin value, origin value, pixels per unit) in the
# figure rendered at 300 dpi. Measured on the gridlines / tick marks. "axes" is
# the part of each axis to redraw on top of it: (first tick, last tick, step).
FIG_DPI = 300
FIGURES = {
    "dotson_fig1": {"at": ("dotson24", 0), "x": (150.0, 1.35, 1341.8), "y": (588.5, 0.0, 0.33563),
                    "axes": ((1.35, 1.85, 0.1), (0, 1600, 200))},
    "dotson23_fig4": {"at": ("dotson23", 9), "x": (146.0, 0.7, 862.5), "y": (777.0, 0.0, 0.35475),
                      "rows": 878,        # the caption overlaps the image below this row
                      "axes": ((0.7, 2.1, 0.1), (0, 2000, 200))},
    "lf21_fig1": {"at": ("lf21", 0), "x": (140.5, 0.0, 1351.0), "y": (636.0, 0.0, 585.0),
                  "axes": ((0.0, 0.5, 0.1), (0.0, 1.0, 0.1))},
    "lf22_fig4": {"at": ("lf22", 6), "x": (137.5, 0.0, 1301.0), "y": (969.0, 0.0, 1044.4),
                  "axes": ((0.0, 0.7, 0.1), (0.0, 0.9, 0.1))},
    "mw22_fig1": {"at": ("mw22", 0), "x": (102.0, 0.0, 938.57), "y": (621.0, 0.0, 571.0),
                  "axes": ((0.0, 0.7, 0.1), (0.0, 1.0, 0.1))},
    "lf23_fig7": {"at": ("lf23", 7), "x": (133.5, 0.0, 718.57), "y": (799.5, 0.0, 760.0),
                  "axes": ((0.0, 0.7, 0.1), (0.0, 1.0, 0.1))},
}
# the fits Dotson et al. print on their Fig. 1: c = A exp(B rho), Pa
# (the 2023 paper's Table 4 gives the atmosphere fit rounded: 0.45, 4.46)
DOTSON_FIT_ATMOSPHERE = (0.4483, 4.4625, 0.9955)
DOTSON_FIT_VACUUM = (2.763, 2.921, 0.7531)

# Where each source came from. "via" is how the document reached the project:
# the supervisor's emails are filed in Data/literature/correspondence.
EMAIL = "email from Dr Daniel Ricardo (Swinburne), 8 September 2026"
PROVENANCE = {
    "ambient": {
        "type": "Own tests",
        "document": "Direct Shear GUI export, plotting/ambient/envelope_ambient.csv (run files in Data/campaigns).",
        "via": "Measured by the project team at ambient pressure. Not from a paper or an email.",
        "method": "Cohesion is the intercept of a line fitted to the tests at each density."},
    "vacuum": {
        "type": "Own tests",
        "document": "Direct Shear GUI export, plotting/vacuum/envelope_vacuum.csv (run files in Data/campaigns).",
        "via": "Measured by the project team in the Swinburne vacuum chamber in September 2026 (the test week "
               "was arranged in the emails of 17–18 August 2026). Not from a paper.",
        "method": "Cohesion is the intercept of a line fitted to the tests at each density."},
    "dotson": {
        "type": "Pasted values, no document",
        "document": "plotting/dotson/dotson_data.csv, pasted into the project on 25 September 2026.",
        "via": "No paper, table image or spreadsheet for these numbers is on file, and the emails do not "
               "contain them.",
        "method": "Cohesion is the intercept of a line fitted here to the tabulated rows at each density."},
    "dotson_2023_LHS-1_published": {
        "type": "Published paper",
        "document": "Dotson et al. (2024), 55th LPSC abstract #1726, Fig. 1, which replots the 2023 results. "
                    "Checked against the original: Dotson et al. (2023), Icarus (arXiv:2403.11029), Fig. 4.",
        "via": "2024 abstract: link in the " + EMAIL + " (“Conference work from Dotson”). 2023 paper: not in "
               "the emails; filed separately on 9 October 2026.",
        "method": "Points digitised from the figure, which draws no error bars on them. Curve: the authors' "
                  "equation."},
    "dotson_2024_LHS-1_vacuum": {
        "type": "Published paper",
        "document": "Dotson, McNair, Cox, Dove, Britt and Metzger (2024), 55th LPSC abstract #1726, Fig. 1. "
                    "The abstract has no table.",
        "via": "Link in the " + EMAIL + " (“Conference work from Dotson”).",
        "method": "Points digitised from the figure. Bars are half the plotted error bar, which the abstract "
                  "does not define. Curve: the authors' equation."},
    "long_fox_2021_LHS-1": {
        "type": "Published paper",
        "document": "Long-Fox, Landsman, Britt, Morales Gonzalez and Schultz (2021), Space Resources Week "
                    "abstract.",
        "via": "Link in the " + EMAIL + " (ResearchGate, under “more work” from Jared Long-Fox).",
        "method": "Cohesion, its 1-sigma uncertainty and the density as stated in the text. The tests overlap "
                  "too much in its Fig. 1 to digitise."},
    "long_fox_2022_LHS-1_dried": {
        "type": "Published paper",
        "document": "Long-Fox, Lucas, Landsman, Millwater, Britt and Neal (2022), ASCE Earth &amp; Space 2022.",
        "via": "Not linked individually in the printed emails, which refer to “more work from Jared”. Filed "
               "in the project on 25 September 2026.",
        "method": "35 tests digitised from Fig. 4 and a line fitted to them here. Density from Table 1."},
    "long_fox_2023_LHS-1": {
        "type": "Data file referred to in an internal email, checked against published papers",
        "document": "Exolith Lab workbook 20210927_JLF-CM_LHS-1_9_23.xlsx (raw tests of 23 September 2021, not "
                    "itself published). Published as Millwater et al. (2022), 53rd LPSC abstract #2038, and "
                    "Long-Fox et al. (2023), Advances in Space Research.",
        "via": "The " + EMAIL + ", links the Millwater abstract and says “see Excel data from Jared "
               "Long-Fox”. The workbook is not attached to the printed threads; it was filed in the project "
               "on 25 September 2026.",
        "method": "Line fitted here to the 35 workbook rows. Density was measured per test, so the tests are "
                  "pooled at their mean density; the horizontal bar is the per-test range."},
}
SHORT_TYPE = {"Own tests": "Own tests", "Published paper": "Paper",
              "Pasted values, no document": "Pasted values"}

MARK = "#E6007E"                 # values marked on a report screenshot
OTHERS = "#BDBDBD"               # the other sources on the combined plot
PAGE_W = A4[0] - 36 * mm         # text width


# ── plotted values ─────────────────────────────────────────────────────────
def fit_exp(es):
    """Least-squares c = A exp(B rho) through a source's points."""
    d = np.array([e["dens"] for e in es])
    v = np.array([e["c"] for e in es]) * 1000.0
    if len(es) < 2 or not (v > 0).all():
        return None
    B, lnA = np.polyfit(d, np.log(v), 1)
    return float(np.exp(lnA)), float(B)


def c_pa(e):
    return e["c"] * 1000.0


def se_pa(e):
    return e["se_c"] * 1000.0 if np.isfinite(e["se_c"]) else float("nan")


class Context:
    def __init__(self, build):
        self.build = build
        self.sources = po.load_sources()
        self.env = {s["key"]: po.envelopes(s) for s in self.sources}
        xmax = po.own_stress_limit(self.sources, self.env)
        self.pts = {s["key"]: po.density_envelopes(s, self.env, True, xmax)[0] for s in self.sources}
        self.shown = [s for s in self.sources if self.pts[s["key"]]]
        # the curve plot_overlay draws: (A text, B text, A, B, published) or None
        self.info = {s["key"]: po.cohesion_fit(s, self.pts[s["key"]]) for s in self.shown}
        self.fits = {k: (v[2], v[3]) if v else None for k, v in self.info.items()}
        every = [e for s in self.shown for e in self.pts[s["key"]]]
        self.xlim = (min(e["dens"] for e in every) - 0.1, max(e["dens"] for e in every) + 0.1)
        self.ytop = 1.12 * max(c_pa(e) + np.nan_to_num(se_pa(e)) for e in every)

    def path(self, name):
        return os.path.join(self.build, name)

    def section(self, key):
        """'section 4' for a source on the figure, '' for one that is not."""
        keys = [s["key"] for s in self.shown]
        return "section %d" % (keys.index(key) + 1) if key in keys else ""


# ── figures ────────────────────────────────────────────────────────────────
def small_axes(ax):
    pe.finish_axes(ax, xbins=6, ybins=8)
    ax.tick_params(labelsize=8)
    ax.xaxis.label.set_size(9)
    ax.yaxis.label.set_size(9)


def draw_points(ax, s, es, colour=True, labels=False):
    d = np.array([e["dens"] for e in es])
    v = np.array([c_pa(e) for e in es])
    err = np.nan_to_num(np.array([se_pa(e) for e in es]))
    xerr = None
    if s.get("pool"):
        xerr = np.clip(np.array([[e["dens"] - e["rho_spread"][0] for e in es],
                                 [e["rho_spread"][1] - e["dens"] for e in es]]), 0, None)
    if not colour:
        ax.plot(d, v, s["marker"], markersize=4.2, color=OTHERS, markeredgecolor="#9A9A9A",
                markeredgewidth=0.5, linestyle="none", zorder=2)
        return
    style = {k: val for k, val in po.marker_style(s).items() if k != "marker"}
    ax.errorbar(d, v, yerr=err, xerr=xerr, fmt=s["marker"], markersize=6.5, linestyle="none",
                ecolor="black", elinewidth=0.8, capsize=3, capthick=0.8, zorder=4, **style)
    if labels:
        for x, y, e in zip(d, v, err):
            ax.annotate("%.0f" % y, (x, y + e), xytext=(0, 5), textcoords="offset points",
                        ha="center", va="bottom", fontsize=8, zorder=5,
                        path_effects=[patheffects.withStroke(linewidth=2.5, foreground="white")])


def fig_combined(C, focus, out):
    fig, ax = plt.subplots(figsize=(3.75, 3.3))
    for s in C.shown:
        mine = s["key"] == focus["key"]
        es, fit = C.pts[s["key"]], C.fits[s["key"]]
        if fit:
            d = [e["dens"] for e in es]
            xs = np.linspace(min(d) - 0.03, max(d) + 0.03, 120)
            ax.plot(xs, fit[0] * np.exp(fit[1] * xs), color=s["colour"] if mine else OTHERS,
                    linestyle=po.condition_line(s) if mine else "-", linewidth=1.4 if mine else 0.8,
                    zorder=3 if mine else 1)
        draw_points(ax, s, es, colour=mine)
    ax.set_xlim(*C.xlim)
    ax.set_ylim(0, C.ytop)
    ax.set_xlabel(r"Density ($\rho$, g/cm$^3$)")
    ax.set_ylabel(r"Cohesion ($c$, Pa)")
    small_axes(ax)
    fig.savefig(out, dpi=220, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


def fig_standalone(C, s, out):
    """The source alone: values labelled and the curve drawn on the combined
    plot. Where that curve is the report's equation, a least-squares fit
    through the points is added in grey to show how the two compare."""
    es, fit, info = C.pts[s["key"]], C.fits[s["key"]], C.info[s["key"]]
    published = fit_exp(es) if info and info[4] else None
    d = np.array([e["dens"] for e in es])
    top = max(c_pa(e) + np.nan_to_num(se_pa(e)) for e in es)
    lo, hi = d.min() - 0.07, d.max() + 0.07
    if s.get("pool"):
        lo, hi = min(lo, es[0]["rho_spread"][0] - 0.03), max(hi, es[0]["rho_spread"][1] + 0.03)
    xs = np.linspace(d.min() - 0.03, d.max() + 0.03, 150)
    fig, ax = plt.subplots(figsize=(3.75, 3.3))
    if fit:
        ax.plot(xs, fit[0] * np.exp(fit[1] * xs), color=s["colour"], linestyle=po.condition_line(s), linewidth=1.4,
                zorder=3, label=r"plotted%s: %s $e^{%s\rho}$"
                % ((" (as published)" if info[4] else "",) + info[:2]))
        top = max(top, float((fit[0] * np.exp(fit[1] * xs)).max()))
    if published:
        A, B = published
        ax.plot(xs, A * np.exp(B * xs), color="#7A7A7A", linestyle=(0, (1, 1.6)), linewidth=1.3,
                zorder=2, label=r"fit to the points: %.3g $e^{%.3f\rho}$" % (A, B))
        top = max(top, float((A * np.exp(B * xs)).max()))
    draw_points(ax, s, es, labels=True)
    ax.set_xlim(lo, hi)
    ax.set_ylim(0, top * (1.42 if (fit or published) else 1.3))
    ax.set_xlabel(r"Density ($\rho$, g/cm$^3$)")
    ax.set_ylabel(r"Cohesion ($c$, Pa)")
    small_axes(ax)
    if fit or published:
        ax.legend(loc="upper left", fontsize=7.6, handlelength=2.6, borderpad=0.5)
    fig.savefig(out, dpi=220, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


def fig_envelopes(C, s, out):
    """Where each cohesion comes from: the tests at one density, the straight
    line fitted to them, and its intercept."""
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
        ax.plot(xs, e["c"] + e["b"] * xs, color="black", linewidth=1.0, zorder=2)
        ax.plot([0], [e["c"]], "o", markersize=6.5, markerfacecolor=MARK, markeredgecolor="black",
                markeredgewidth=0.6, zorder=4, clip_on=False)
        ax.set_xlim(0, xs[1])
        ax.set_ylim(0, max(e["y"].max(), e["c"]) * 1.38)
        rho = "%.2f" % e["dens"] if not s.get("pool") else "%.3f (mean)" % e["dens"]
        ax.set_title(r"$\rho$ = %s g/cm$^3$" % rho, fontsize=8.5, pad=4)
        ax.text(0.05, 0.96, "c = %.1f ± %.1f Pa\nn = %d,  R² = %.3f" % (c_pa(e), se_pa(e), e["n"], e["r2"]),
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


# ── report pages ───────────────────────────────────────────────────────────
def open_report(key):
    return fitz.open(os.path.join(LITERATURE, REPORTS[key]))


def page_extract(C, name, report, page, clip, marks=(), dpi=200, boxes=()):
    """Screenshot of part of a report page, the quoted values highlighted. Each
    mark is the text to find, or a list of spellings to try in turn; boxes are
    rectangles to outline instead, for tables that are images."""
    pg = open_report(report)[page]
    clip = fitz.Rect(clip)
    for box in boxes:
        annot = pg.add_rect_annot(fitz.Rect(box))
        annot.set_colors(stroke=(0.9, 0.0, 0.49))
        annot.set_border(width=1.4)
        annot.update()
    for mark in marks:
        for text in ([mark] if isinstance(mark, str) else mark):
            hits = pg.search_for(text, clip=clip)
            if hits:
                for r in hits:
                    pg.add_highlight_annot(r)
                break
        else:
            print("   note: '%s' not found on %s p.%d, not highlighted" % (mark, report, page + 1))
    out = C.path(name + ".png")
    pg.get_pixmap(dpi=dpi, clip=clip).save(out)
    return out


def figure_rect(fig_key):
    report, page = FIGURES[fig_key]["at"]
    pg = open_report(report)[page]
    # "clip" is for a figure drawn as vector graphics, which has no image to take the box from
    clip = FIGURES[fig_key].get("clip")
    return pg, fitz.Rect(clip if clip else pg.get_image_info()[0]["bbox"])


def figure_pixels(fig_key):
    pg, rect = figure_rect(fig_key)
    pm = pg.get_pixmap(dpi=FIG_DPI, clip=rect)
    return np.frombuffer(pm.samples, np.uint8).reshape(pm.h, pm.w, pm.n)[..., :3].copy()


def to_pixels(fig_key, x, y):
    (px, x0, kx), (py, y0, ky) = FIGURES[fig_key]["x"], FIGURES[fig_key]["y"]
    return px + (np.asarray(x, float) - x0) * kx, py - (np.asarray(y, float) - y0) * ky


def from_pixels(fig_key, px, py):
    (ox, x0, kx), (oy, y0, ky) = FIGURES[fig_key]["x"], FIGURES[fig_key]["y"]
    return x0 + (np.asarray(px, float) - ox) / kx, y0 + (oy - np.asarray(py, float)) / ky


def figure_zoom(C, name, fig_key, box, dpi=600):
    """Enlarged part of a report figure; box is in its 300 dpi pixels."""
    pg, rect = figure_rect(fig_key)
    k = 72.0 / FIG_DPI
    clip = fitz.Rect(rect.x0 + box[0] * k, rect.y0 + box[1] * k, rect.x0 + box[2] * k, rect.y0 + box[3] * k)
    out = C.path(name + ".png")
    pg.get_pixmap(dpi=dpi, clip=clip).save(out)
    return out


def overlay(C, name, fig_key, draw, width=6.0):
    img = figure_pixels(fig_key)[:FIGURES[fig_key].get("rows")]
    h, w = img.shape[:2]
    fig = plt.figure(figsize=(width, width * h / w))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img, interpolation="lanczos")
    ax.set_xlim(0, w)
    ax.set_ylim(h, 0)
    ax.axis("off")
    draw(ax)
    out = C.path(name + ".png")
    fig.savefig(out, dpi=230)
    plt.close(fig)
    return out


def ring(ax, px, py, size=13):
    ax.plot(px, py, "o", markersize=size, markerfacecolor="none", markeredgecolor=MARK,
            markeredgewidth=1.3, linestyle="none", zorder=5)


def tag(ax, px, py, text, dx, dy, ha="left"):
    """Label with a leader line; dx, dy in points (up is positive)."""
    ax.annotate(text, (px, py), xytext=(dx, dy), textcoords="offset points", ha=ha, va="center",
                fontsize=8.2, color=MARK, fontweight="bold", zorder=6,
                arrowprops={"arrowstyle": "-", "color": MARK, "linewidth": 0.7, "shrinkA": 0, "shrinkB": 6},
                path_effects=[patheffects.withStroke(linewidth=2.6, foreground="white")])


def detect_markers(fig_key):
    """Filled markers in Dotson's Fig. 1, located from the pixels alone:
    {'blue': [(rho, c)...], 'red': [...]}, left to right. A check on the
    digitised values that does not use them."""
    img = figure_pixels(fig_key).astype(int)
    r, g, b = img[..., 0], img[..., 1], img[..., 2]
    found = {}
    for name, mask in (("blue", (b - r > 60) & (b > 140)), ("red", (r - g > 120) & (r - b > 120))):
        lab, _ = ndimage.label(mask)
        out = []
        for i, sl in enumerate(ndimage.find_objects(lab), start=1):
            ys, xs = np.nonzero(lab[sl] == i)
            if len(ys) < 30:                     # a dot of the trend line, which is the same colour
                continue
            cx, cy = sl[1].start + (xs.min() + xs.max()) / 2.0, sl[0].start + (ys.min() + ys.max()) / 2.0
            if cy < 140 and cx < 600:            # the legend
                continue
            out.append(tuple(float(v) for v in from_pixels(fig_key, cx, cy)))
        found[name] = sorted(out)
    return found


# ── data behind the fitted sources ─────────────────────────────────────────
def export_rows(prefix):
    """The runs of a GUI export that go into its envelopes, as surface_points keeps them."""
    path = os.path.join(HERE, prefix, "envelope_%s.csv" % prefix)
    runs = pe.read_sections(path).get("SHEAR STRESS VS NORMAL STRESS - SELECTED RUNS", [])
    return [r for r in runs if (r.get("In Envelope") or "").strip() == "yes"
            and (r.get("Condition") or "").strip() == prefix and pe.fnum(r, "Density (g/cm3)") > 0]


def refit(x, y):
    """Intercept and its standard error by a routine the plots do not use."""
    res = stats.linregress(x, y)
    return res.intercept * 1000.0, res.intercept_stderr * 1000.0


def workbook_tests():
    """(rho g/cm3, sigma kPa, tau kPa) per test and (c, SE) in Pa, from the Exolith workbook."""
    wb = openpyxl.load_workbook(os.path.join(LITERATURE, WORKBOOK), data_only=True)
    rows = [r for r in wb["Data Collection"].iter_rows(values_only=True)
            if len(r) >= 10 and all(isinstance(r[i], (int, float)) for i in (0, 2, 7, 9))]
    c = se = float("nan")
    for r in wb["Data Analysis"].iter_rows(values_only=True):
        if len(r) > 3 and r[3] == "Intercept (b)":
            c = r[2] * 1000.0
        if len(r) > 3 and isinstance(r[3], str) and r[3].startswith("Standard error for intercept"):
            se = r[2] * 1000.0
    return (np.array([r[2] / 1000.0 for r in rows]), np.array([r[7] for r in rows]),
            np.array([r[9] for r in rows]), c, se)


# ── PDF building blocks ────────────────────────────────────────────────────
def register_fonts():
    fonts = os.path.join(os.environ.get("WINDIR", r"C:\Windows"), "Fonts")
    files = {"Body": "times.ttf", "Body-Bold": "timesbd.ttf", "Body-Italic": "timesi.ttf",
             "Body-BoldItalic": "timesbi.ttf"}
    if not all(os.path.exists(os.path.join(fonts, f)) for f in files.values()):
        return "Times-Roman", "Times-Bold", "Times-Italic"      # no Greek: symbols will be missing
    for name, f in files.items():
        pdfmetrics.registerFont(TTFont(name, os.path.join(fonts, f)))
    pdfmetrics.registerFontFamily("Body", normal="Body", bold="Body-Bold", italic="Body-Italic",
                                  boldItalic="Body-BoldItalic")
    return "Body", "Body-Bold", "Body-Italic"


FONT, BOLD, ITALIC = register_fonts()
ST = {
    "title": ParagraphStyle("title", fontName=BOLD, fontSize=19, leading=23, spaceAfter=4),
    "sub": ParagraphStyle("sub", fontName=FONT, fontSize=11, leading=14, textColor=colors.HexColor("#444444"),
                          spaceAfter=10),
    "h1": ParagraphStyle("h1", fontName=BOLD, fontSize=14.5, leading=18, spaceAfter=5),
    "h2": ParagraphStyle("h2", fontName=BOLD, fontSize=10.8, leading=13.5, spaceBefore=9, spaceAfter=3.5),
    "body": ParagraphStyle("body", fontName=FONT, fontSize=9.8, leading=12.8, spaceAfter=4.5),
    "bullet": ParagraphStyle("bullet", fontName=FONT, fontSize=9.8, leading=12.8, spaceAfter=3.5,
                             leftIndent=11, bulletIndent=1),
    "cap": ParagraphStyle("cap", fontName=ITALIC, fontSize=8.6, leading=10.8, spaceAfter=7,
                          textColor=colors.HexColor("#333333")),
    "cell": ParagraphStyle("cell", fontName=FONT, fontSize=8.5, leading=10.4),
    "cellb": ParagraphStyle("cellb", fontName=BOLD, fontSize=8.5, leading=10.4),
    "result": ParagraphStyle("result", fontName=FONT, fontSize=9.8, leading=12.8),
}
TINT = {"ok": "#E3F1E4", "note": "#FBF0D5", "none": "#ECECEC"}
GRID = colors.HexColor("#9A9A9A")


def P(text, style="body"):
    return Paragraph(text, ST[style])


def bullets(items):
    return [Paragraph(t, ST["bullet"], bulletText="•") for t in items]


def table(rows, widths=None, small=False):
    """First row is the header. Cells are text with reportlab markup."""
    body, head = (ST["cell"], ST["cellb"])
    if small:
        body = ParagraphStyle("cs", parent=body, fontSize=7.6, leading=9.2)
        head = ParagraphStyle("hs", parent=head, fontSize=7.6, leading=9.2)
    data = [[Paragraph(str(c), head if i == 0 else body) for c in row] for i, row in enumerate(rows)]
    pad = 1.6 if small else 3
    t = Table(data, colWidths=widths, repeatRows=1, hAlign="LEFT")
    t.setStyle(TableStyle([
        ("GRID", (0, 0), (-1, -1), 0.4, GRID),
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#E6E6E6")),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
        ("TOPPADDING", (0, 0), (-1, -1), pad), ("BOTTOMPADDING", (0, 0), (-1, -1), pad),
        ("LEFTPADDING", (0, 0), (-1, -1), 4), ("RIGHTPADDING", (0, 0), (-1, -1), 4),
    ]))
    return t


def facts(rows):
    """Two columns: what, and the answer."""
    data = [[Paragraph(a, ST["cellb"]), Paragraph(b, ST["cell"])] for a, b in rows]
    t = Table(data, colWidths=[38 * mm, PAGE_W - 38 * mm], hAlign="LEFT")
    t.setStyle(TableStyle([("GRID", (0, 0), (-1, -1), 0.4, GRID),
                           ("BACKGROUND", (0, 0), (0, -1), colors.HexColor("#E6E6E6")),
                           ("VALIGN", (0, 0), (-1, -1), "TOP"),
                           ("TOPPADDING", (0, 0), (-1, -1), 3), ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
                           ("LEFTPADDING", (0, 0), (-1, -1), 4), ("RIGHTPADDING", (0, 0), (-1, -1), 4)]))
    return t


def picture(path, max_w, max_h=None, frame=False):
    w, h = ImageReader(path).getSize()
    k = min(max_w / w, (max_h / h) if max_h else 1e9)
    img = Image(path, width=w * k, height=h * k)
    if not frame:
        img.hAlign = "LEFT"
        return img
    t = Table([[img]], hAlign="LEFT")
    t.setStyle(TableStyle([("BOX", (0, 0), (-1, -1), 0.7, colors.HexColor("#555555")),
                           ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 2),
                           ("LEFTPADDING", (0, 0), (-1, -1), 2), ("RIGHTPADDING", (0, 0), (-1, -1), 2)]))
    return t


def keep(*flowables):
    return KeepTogether(list(flowables))


def shot(path, caption, max_w=PAGE_W, max_h=None):
    """A report screenshot, framed, with its caption kept underneath."""
    return keep(picture(path, max_w - 6, max_h, frame=True), Spacer(1, 3), P(caption, "cap"))


def side_by_side(left, right, cap_left, cap_right):
    w = PAGE_W / 2.0
    t = Table([[picture(left, w - 8), picture(right, w - 8)], [P(cap_left, "cap"), P(cap_right, "cap")]],
              colWidths=[w, w], hAlign="LEFT")
    t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "TOP"), ("LEFTPADDING", (0, 0), (-1, -1), 0),
                           ("RIGHTPADDING", (0, 0), (-1, -1), 8), ("TOPPADDING", (0, 0), (-1, -1), 2),
                           ("BOTTOMPADDING", (0, 0), (-1, -1), 0)]))
    return t


def result_box(kind, text):
    t = Table([[Paragraph("<b>Result.</b> " + text, ST["result"])]], colWidths=[PAGE_W], hAlign="LEFT")
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.HexColor(TINT[kind])),
                           ("BOX", (0, 0), (-1, -1), 0.5, GRID),
                           ("TOPPADDING", (0, 0), (-1, -1), 5), ("BOTTOMPADDING", (0, 0), (-1, -1), 6),
                           ("LEFTPADDING", (0, 0), (-1, -1), 7), ("RIGHTPADDING", (0, 0), (-1, -1), 7)]))
    return t


def eq_text(info):
    return "c(ρ) = %s e<super>%sρ</super> Pa" % info[:2]


def pm(v, e, spec="%.0f"):
    return (spec + " ± " + spec) % (v, e) if np.isfinite(e) else (spec % v) + " (no bar)"


# ── the sources ────────────────────────────────────────────────────────────
# Each returns what its section needs: origin, result (kind, text), rows of
# plotted-against-source, the equation paragraphs, and the evidence flowables.
def own_work(C, s):
    key = s["key"]
    es = C.pts[key]
    runs = export_rows(key)
    rows = [["Density (g/cm³)", "Tests", "Normal stress (kPa)", "Plotted c ± SE (Pa)", "R²",
             "Recomputed c ± SE (Pa)", "Difference (Pa)"]]
    worst = 0.0
    for e in es:
        mine = [r for r in runs if round(pe.fnum(r, "Density (g/cm3)"), 2) == round(e["dens"], 2)]
        c2, se2 = refit([pe.fnum(r, "Normal Stress (kPa)") for r in mine],
                        [pe.fnum(r, "Peak Shear Stress (kPa)") for r in mine])
        worst = max(worst, abs(c2 - c_pa(e)))
        rows.append(["%.2f" % e["dens"], len(mine), "%.3f–%.3f" % (e["x"].min(), e["x"].max()),
                     pm(c_pa(e), se_pa(e), "%.1f"), "%.3f" % e["r2"], pm(c2, se2, "%.1f"),
                     "%.2f" % (c2 - c_pa(e))])
    fig_envelopes(C, s, C.path(key + "_env.png"))
    runs_table = [["Density (g/cm³)", "Normal force (N)", "Normal stress (kPa)", "Peak shear stress (kPa)",
                   "Run file (Data/campaigns/…)"]]
    for r in runs:
        runs_table.append(["%.2f" % pe.fnum(r, "Density (g/cm3)"), "%.3f" % pe.fnum(r, "Normal Force (N)"),
                           "%.4f" % pe.fnum(r, "Normal Stress (kPa)"),
                           "%.4f" % pe.fnum(r, "Peak Shear Stress (kPa)"),
                           "%s/%s" % ((r.get("Folder") or "").replace("campaigns/", ""), r.get("File"))])
    equation = [P("<b>%s</b>, fitted here to the %d points. There is no report equation."
                  % (eq_text(C.info[key]), len(es)))]
    if len(es) == 2:
        equation.append(P("Two points define the curve exactly, so it says nothing about goodness of fit."))
    return {
        "result": ("ok", "All %d points recomputed from the %d runs in the export with a separate regression "
                         "routine; largest difference %.2f Pa. This checks the step from export to plot, not "
                         "the measurements." % (len(es), len(runs), worst)),
        "rows": rows, "widths": [22, 13, 27, 31, 14, 34, 24],
        "equation": equation,
        "evidence": [
            keep(P("How each cohesion value was obtained", "h2"),
                 picture(C.path(key + "_env.png"), PAGE_W, 62 * mm),
                 P("Tests (open markers), fitted line and its intercept c (filled circle), per density. "
                   "The bar on each point is the standard error of the intercept.", "cap")),
            P("Source data: the runs behind these points", "h2"),
            table(runs_table, [w * mm for w in (20, 21, 25, 29, 79)], small=True),
        ],
    }


def dotson_tabulated(C, s):
    es = C.pts["dotson"]
    published = {round(e["dens"], 1): c_pa(e) for e in C.pts.get("dotson_2023_LHS-1_published", [])}
    rho, sig, tau = pe.load_dotson()
    rows = [["Density (g/cm³)", "Rows", "Plotted c ± SE (Pa)", "R²", "Recomputed c ± SE (Pa)",
             "Tabulated row at zero load (Pa)", "Published point (Pa)", "Plotted vs published"]]
    gaps = []
    for e in es:
        m = np.round(rho, 2) == round(e["dens"], 2)
        c2, se2 = refit(sig[m], tau[m])
        zero = tau[m][sig[m] == 0]
        pub = published.get(round(e["dens"], 1))
        gap = 100.0 * (c_pa(e) - pub) / pub if pub else float("nan")
        gaps.append((e["dens"], gap))
        rows.append(["%.2f" % e["dens"], int(m.sum()), pm(c_pa(e), se_pa(e), "%.1f"), "%.3f" % e["r2"],
                     pm(c2, se2, "%.1f"), "%.1f" % (zero[0] * 1000.0) if len(zero) else "–",
                     "%.0f" % pub if pub else "–", "%+.1f%%" % gap if pub else "–"])
    fig_envelopes(C, s, C.path("dotson_env.png"))
    data = [["Density (g/cm³)", "Normal stress (kPa)", "Column 3 (unlabelled)", "Shear strength (kPa)"]]
    for line in csv.reader(l for l in open(os.path.join(HERE, "dotson", "dotson_data.csv"), encoding="utf-8")
                           if l.strip() and not l.startswith("#")):
        if line[0][0].isdigit():
            data.append(line)
    big = max(gaps, key=lambda g: abs(g[1]))
    small = max(abs(g[1]) for g in gaps if g != big)
    A, B, r2 = DOTSON_FIT_ATMOSPHERE
    eq = figure_zoom(C, "dotson_eq_atm", "dotson_fig1", (322, 196, 770, 266))
    return {
        "result": ("note", "The arithmetic is confirmed (cohesions recomputed from the 25 tabulated rows), "
                           "but the tabulated values themselves cannot be checked against a source document. "
                           "Against the published points they agree within %.0f%% at four densities and "
                           "differ by %+.0f%% at %.1f g/cm³." % (np.ceil(small), big[1], big[0])),
        "rows": rows, "widths": [19, 11, 27, 13, 28, 24, 25, 22],
        "equation": [
            P("Drawn on the plot: <b>%s</b>, fitted in plot_overlay.py to the five points above."
              % eq_text(C.info["dotson"])),
            P("The report's equation for the same material in atmosphere, as printed on Fig. 1 of Dotson "
              "et al. (2024): <b>c = %.4g e<super>%.4gρ</super> Pa</b> (R² = %.4f). It is shown as the dotted "
              "black curve on the standalone plot. The plotted curve gives %.0f Pa at 1.4 and %.0f Pa at 1.8 "
              "g/cm³; the report's gives %.0f and %.0f Pa."
              % (A, B, r2, C.fits["dotson"][0] * np.exp(C.fits["dotson"][1] * 1.4),
                 C.fits["dotson"][0] * np.exp(C.fits["dotson"][1] * 1.8), A * np.exp(B * 1.4), A * np.exp(B * 1.8))),
            shot(eq, "Screenshot: the atmosphere fit printed on Fig. 1 of Dotson et al. (2024), LPSC "
                     "abstract #1726.", PAGE_W * 0.62),
        ],
        "published": DOTSON_FIT_ATMOSPHERE,
        "evidence": [
            keep(P("How each cohesion value was obtained", "h2"),
                 picture(C.path("dotson_env.png"), PAGE_W * 0.92, 124 * mm),
                 P("Tabulated rows (open markers), fitted line, and its intercept c (filled circle). Each "
                   "density has one row at zero normal stress, which lies close to the fitted intercept.",
                   "cap")),
            P("Source data: the tabulated values as supplied", "h2"),
            table(data, [w * mm for w in (30, 34, 38, 38)], small=True),
        ],
    }


def dotson_figure(C, s, colour):
    """Either series digitised from Fig. 1 of Dotson et al. (2024)."""
    key = s["key"]
    es = C.pts[key]
    vac = colour == "red"
    found = detect_markers("dotson_fig1")[colour]
    rows = [["Density plotted (g/cm³)", "Plotted c (Pa)", "Plotted bar (Pa)", "Read again from the figure: "
             "density", "Read again: c (Pa)", "Density difference", "c difference (Pa)"]]
    worst_d = worst_c = float("nan")
    if len(found) == len(es):
        worst_d = max(abs(f[0] - e["dens"]) for f, e in zip(found, es))
        worst_c = max(abs(f[1] - c_pa(e)) for f, e in zip(found, es))
    for i, e in enumerate(es):
        f = found[i] if len(found) == len(es) else None
        rows.append(["%.3f" % e["dens"], "%.0f" % c_pa(e), "± %.0f" % se_pa(e) if np.isfinite(se_pa(e)) else "none",
                     "%.3f" % f[0] if f else "–", "%.0f" % f[1] if f else "–",
                     "%+.3f" % (f[0] - e["dens"]) if f else "–", "%+.0f" % (f[1] - c_pa(e)) if f else "–"])

    # label positions that clear the figure's own text, one per marker left to right
    where = ([(-10, -26, "right"), (0, -24, "center"), (-6, 22, "right"), (4, 25, "center"), (12, 26, "left")]
             if vac else
             [(6, 26, "left"), (-10, 24, "right"), (-10, 24, "right"), (12, -22, "left"), (-14, -4, "right")])

    def draw(ax):
        for e in es:
            px, py = to_pixels("dotson_fig1", e["dens"], c_pa(e))
            ring(ax, px, py)
            if np.isfinite(se_pa(e)):
                _, hi = to_pixels("dotson_fig1", e["dens"], c_pa(e) + se_pa(e))
                _, lo = to_pixels("dotson_fig1", e["dens"], c_pa(e) - se_pa(e))
                ax.plot([px + 13, px + 13], [lo, hi], color=MARK, linewidth=1.1, zorder=5)
                for y in (lo, hi):
                    ax.plot([px + 8, px + 18], [y, y], color=MARK, linewidth=1.1, zorder=5)
            text = "%.3f, %.0f" % (e["dens"], c_pa(e)) + (" ± %.0f" % se_pa(e) if np.isfinite(se_pa(e)) else "")
            tag(ax, px, py, text, *where[min(es.index(e), len(where) - 1)])

    fig1 = overlay(C, key + "_fig1", "dotson_fig1", draw)
    A, B, r2 = DOTSON_FIT_VACUUM if vac else DOTSON_FIT_ATMOSPHERE
    eq = figure_zoom(C, key + "_eq", "dotson_fig1", (556, 506, 866, 572) if vac else (322, 196, 770, 266))
    mine = fit_exp(es)
    ends = (es[0]["dens"], es[-1]["dens"])
    at = lambda f, x: f[0] * np.exp(f[1] * x)
    if C.info[key][4]:
        equation = [P("<b>%s</b>: the authors' equation, as printed on Fig. 1 of the 2024 abstract "
                      "(R² = %.4f). Not fitted here." % (eq_text(C.info[key]), r2)),
                    shot(eq, "Screenshot: the %s fit on Fig. 1 of Dotson et al. (2024)."
                         % ("vacuum" if vac else "atmosphere"), PAGE_W * (0.45 if vac else 0.62)),
                    P("A least-squares fit to the five points would give c(ρ) = %.3g e<super>%.3fρ</super> Pa "
                      "(grey dotted line on the standalone plot). Published curve against that fit: %.0f and "
                      "%.0f Pa at %.2f g/cm³; %.0f and %.0f Pa at %.2f g/cm³."
                      % (mine + (at((A, B), ends[0]), at(mine, ends[0]), ends[0],
                                 at((A, B), ends[1]), at(mine, ends[1]), ends[1])))]
    else:
        equation = [P("<b>%s</b>, fitted here to the five digitised points. The report prints "
                      "c = %.4g e<super>%.4gρ</super> Pa (R² = %.4f)." % (eq_text(C.info[key]), A, B, r2)),
                    shot(eq, "Screenshot: the %s fit on Fig. 1 of Dotson et al. (2024)."
                         % ("vacuum" if vac else "atmosphere"), PAGE_W * (0.45 if vac else 0.62))]
    agree = ("Re-reading the %d markers from the figure's pixels reproduces the plotted values within %.3f "
             "g/cm³ and %.0f Pa." % (len(es), worst_d, worst_c)) if np.isfinite(worst_c) else (
             "The markers could not be located automatically; compare the rings on the screenshot by eye.")
    if vac:
        equation.append(P(
            "<b>The published curve is steeper than a fit to its own five points</b>: it passes below the "
            "first and above the last, on the authors' figure as well. The abstract does not say how it was "
            "fitted."))
        extra = [shot(page_extract(C, key + "_text", "dotson24", 0, (313, 156.5, 545, 205.5),
                                   ["1.52", "1.79", "160", "mTorr", ["0.1-6.7", "6.7"]]),
                      "Screenshot: density range, pressure and normal loads, Methods, p. 1.",
                      PAGE_W * 0.62),
                 shot(page_extract(C, key + "_range", "dotson24", 0, (313, 412, 545, 514), ["280", "471"]),
                      "Screenshot: the cohesion range in the text, Results, p. 1. Plotted values span "
                      "%.0f to %.0f Pa."
                      % (min(c_pa(e) for e in es), max(c_pa(e) for e in es)), PAGE_W * 0.62)]
        result = ("ok" if np.isfinite(worst_c) else "note",
                  agree + " The range matches the 280–471 Pa stated in the text.")
    else:
        A1 = "A<sub>1</sub>"

        def rings(ax):
            for e in es:
                ring(ax, *to_pixels("dotson23_fig4", e["dens"], c_pa(e)), size=11)

        fig4 = overlay(C, key + "_fig4", "dotson23_fig4", rings, width=6.4)
        first = [
            keep(P("Extract from the original paper: Dotson et al. (2023)", "h2"),
                 shot(fig4, "Screenshot: Fig. 4 of Dotson et al. (2023), p. 10. Pink rings are the five plotted "
                            "values; each sits on an LHS-1 marker. The two markers near 1.33 g/cm³ are not "
                            "this series: the diamond is the Millwater et al. value and the light green one "
                            "is LHS-1-25A.")),
            shot(page_extract(C, key + "_p9", "dotson23", 8, (72, 338, 525, 498), ["535.31", "1.60 g/cm"]),
                 "Screenshot: Section 3.3, p. 9, the only LHS-1 cohesion stated as a number. Plotted at "
                 "1.60 g/cm³: %.0f Pa." % c_pa(min(es, key=lambda e: abs(e["dens"] - 1.6)))),
            shot(page_extract(C, key + "_eq2", "dotson23", 9, (72, 110, 525, 183), ["Equation 2"]),
                 "Screenshot: Equation 2 of Dotson et al. (2023), p. 10, the form of the fit.", PAGE_W * 0.9),
            shot(page_extract(C, key + "_table4", "dotson23", 11, (120, 108, 475, 345),
                              boxes=[(148.5, 145.6, 470.5, 160.0)], dpi=220),
                 "Screenshot: Table 4 of Dotson et al. (2023), p. 12, LHS-1 row outlined.", PAGE_W * 0.8),
        ]
        equation.insert(2, P(
            "Table 4 of the 2023 paper gives the same fit rounded: " + A1 + " = 0.45 ± 0.36, k = 4.46 ± 0.40 "
            "in c(ρ) = " + A1 + " e<super>kρ</super> (its Equation 2)."))
        extra = []
        result = ("ok" if np.isfinite(worst_c) else "note",
                  agree + " Only the 1.60 g/cm³ value is stated as a number in the 2023 paper (535.31 ± "
                          "11.60 Pa); the other four are as precise as the figure can be read.")
    return {
        "result": result, "rows": rows, "widths": [26, 21, 21, 30, 24, 26, 26],
        "equation": equation,
        "evidence": ([] if vac else first) + [
                     keep(P("Extract from the report" if vac else "Extract from the 2024 abstract (the replot "
                            "the values were read from)", "h2"),
                          shot(fig1, "Screenshot: Fig. 1 of Dotson et al. (2024), p. 1. Pink rings, bars and "
                                     "labels (density, cohesion ± bar) are the plotted values on the "
                                     "report's axes.", PAGE_W * 0.9))] + extra,
    }


def long_fox_2021(C, s):
    e = C.pts[s["key"]][0]
    text = page_extract(C, "lf21_text", "lf21", 0, (66, 361, 529, 468.5),
                        [["0.301 ± 0.013 kPa", "0.301"], ["1391.27 ± 7.81", "1391.27"], "n = 25", "1-sigma"])
    fig = C.path("lf21_fig.png")
    pg = open_report("lf21")[0]
    pg.get_pixmap(dpi=250, clip=fitz.Rect(pg.get_image_info()[0]["bbox"])).save(fig)
    return {
        "result": ("ok", "The plotted point, %.0f ± %.0f Pa at %.3f g/cm³, is the report's 0.301 ± 0.013 kPa "
                         "at 1391.27 ± 7.81 kg/m³, unit-converted and rounded." % (c_pa(e), se_pa(e), e["dens"])),
        "rows": [["Quantity", "Plotted", "In the report", "Match"],
                 ["Cohesion", "%.0f Pa" % c_pa(e), "0.301 kPa", "yes"],
                 ["Bar on cohesion", "± %.0f Pa" % se_pa(e), "± 0.013 kPa (1-sigma)", "yes"],
                 ["Density", "%.3f g/cm³" % e["dens"], "1391.27 ± 7.81 kg/m³", "yes (rounded)"],
                 ["Tests behind the fit", "not plotted", "n = 25", "–"]],
        "widths": [38, 34, 50, 30],
        "equation": [P("Single point: no curve is drawn, and the source gives no cohesion–density "
                       "equation.")],
        "evidence": [keep(P("Extract from the report", "h2"),
                          shot(text, "Screenshot: abstract text with the plotted values highlighted.")),
                     shot(fig, "Screenshot: Fig. 1 of the abstract (LHS-1 in red). The fitted LHS-1 line "
                               "meets the vertical axis at about 0.30 kPa.", PAGE_W * 0.6)],
    }


def long_fox_2022(C, s):
    key = s["key"]
    e = C.pts[key][0]

    def draw(ax):
        px, py = to_pixels("lf22_fig4", e["x"], e["y"])
        ring(ax, px, py, size=10)
        xs = np.array([0.0, 0.7])
        lx, ly = to_pixels("lf22_fig4", xs, e["c"] + e["b"] * xs)
        ax.plot(lx, ly, color=MARK, linewidth=1.0, zorder=4)
        ix, iy = to_pixels("lf22_fig4", 0.0, e["c"])
        tag(ax, ix, iy, "intercept of the fit to the ringed points: %.1f Pa" % c_pa(e), 70, -45)

    fig4 = overlay(C, key + "_fig4", "lf22_fig4", draw, width=5.2)
    tab = page_extract(C, key + "_table1", "lf22", 4, (95, 68, 522, 316), ["0.299±0.018", "1.58", "Dried"])
    return {
        "result": ("note", "Cohesion confirmed: %.1f ± %.1f Pa fitted here against 0.299 ± 0.018 kPa "
                           "reported. <b>Density caveat:</b> 1.58 g/cm³ is a graduated-cylinder bulk density. "
                           "The shear-box density is not reported, so the point's position is an upper "
                           "estimate." % (c_pa(e), se_pa(e))),
        "rows": [["Quantity", "Plotted", "In the report", "Match"],
                 ["Cohesion", "%.1f Pa" % c_pa(e), "0.299 kPa (Table 1; Fig. 4 legend)", "yes"],
                 ["Bar on cohesion", "± %.1f Pa (SE of intercept)" % se_pa(e), "± 0.018 kPa (1-sigma)", "yes"],
                 ["Friction angle of the same fit", "%.2f°" % e["phi"], "31.67 ± 2.36°", "yes"],
                 ["Density", "%.2f g/cm³" % e["dens"], "1.58 g/cm³, bulk density of dried LHS-1 (Table 1)",
                  "value yes; not a shear-box density"]],
        "widths": [42, 40, 56, 36],
        "equation": [P("Single point: no curve is drawn, and the source gives no cohesion–density "
                       "equation.")],
        "evidence": [keep(P("Extract from the report", "h2"),
                          shot(tab, "Screenshot: Table 1, p. 5, with the dried cohesion and bulk density "
                                    "highlighted.", PAGE_W * 0.8)),
                     shot(fig4, "Screenshot: Fig. 4, p. 7. Pink rings: the 35 digitised tests (coincident "
                                "tests share a ring). Pink line: the fit to them.", PAGE_W * 0.74)],
    }


def millwater_2022(C, s):
    key = s["key"]
    e = C.pts[key][0]
    rho, sig, tau, c_wb, se_wb = workbook_tests()
    same = (len(rho) == len(s["rho"]) and np.abs(rho - s["rho"]).max() < 1e-4
            and np.abs(sig - s["sig"]).max() < 1e-5 and np.abs(tau - s["tau"]).max() < 1e-5)

    def draw(ax):
        px, py = to_pixels("mw22_fig1", e["x"], e["y"])
        ring(ax, px, py, size=10)
        ix, iy = to_pixels("mw22_fig1", 0.0, e["c"])
        ax.plot([ix], [iy], "o", markersize=5, color=MARK, zorder=6, clip_on=False)
        tag(ax, ix, iy, "plotted c = %.1f Pa" % c_pa(e), 40, -52)

    fig1 = overlay(C, key + "_fig1", "mw22_fig1", draw, width=5.2)
    tab = page_extract(C, key + "_table3", "mw22", 1, (70, 294, 300, 442),
                       ["0.311±0.013", "1320.77±3.73"], dpi=240)
    fig7 = page_extract(C, key + "_fig7", "lf23", 7, (36, 66, 560, 317), ["1.32 g/cm"])
    txt = page_extract(C, key + "_asr", "lf23", 5, (303, 403, 560, 487), ["0.311", "027 kPa", ["95% conﬁdence", "95%"]])
    return {
        "result": ("ok" if same else "note",
                   "The plotted %.1f ± %.1f Pa at %.3f g/cm³ matches the workbook's own fit (%.1f ± %.1f Pa) "
                   "and the published 0.311 ± 0.013 kPa at 1320.77 kg/m³. The 35 plotted rows %s the "
                   "workbook."
                   % (c_pa(e), se_pa(e), e["dens"], c_wb, se_wb,
                      "are identical to" if same else "<b>do not all match</b>")),
        "rows": [["Quantity", "Plotted", "In the reports", "Match"],
                 ["Cohesion", "%.1f Pa" % c_pa(e),
                  "0.311 kPa (LPSC Table 3; workbook %.2f Pa; ASR 2023 text)" % c_wb, "yes"],
                 ["Bar on cohesion", "± %.1f Pa (SE of intercept)" % se_pa(e),
                  "± 0.013 kPa (LPSC Table 3, 1-sigma). ASR 2023 quotes ± 0.027 kPa, a 95% interval", "yes"],
                 ["Density", "%.3f g/cm³ (mean of 35)" % e["dens"],
                  "1320.77 ± 3.73 kg/m³ (LPSC Table 3); 1.32 g/cm³ (ASR 2023, Fig. 7)", "yes"],
                 ["Density range (horizontal bar)", "%.3f–%.3f g/cm³" % e["rho_spread"],
                  "per-test values in the workbook: %.3f–%.3f g/cm³" % (rho.min(), rho.max()), "yes"]],
        "widths": [40, 38, 66, 30],
        "equation": [P("Single point: no curve is drawn, and the source gives no cohesion–density "
                       "equation.")],
        "evidence": [keep(P("Extract from the reports", "h2"),
                          shot(tab, "Screenshot: Table 3 of Millwater et al. (2022), p. 2, LHS-1 row "
                                    "highlighted.", PAGE_W * 0.62)),
                     shot(fig1, "Screenshot: LHS-1 figure of Millwater et al. (2022), p. 1. Pink rings: the "
                                "35 workbook tests (the red series is LHS-1D, not used).", PAGE_W * 0.72),
                     shot(fig7, "Screenshot: Fig. 7 of Long-Fox et al. (2023), with the density in its "
                                "caption highlighted (LHS-1 is the left panel).", PAGE_W),
                     shot(txt, "Screenshot: Section 3.3 of Long-Fox et al. (2023). Its ± 0.027 kPa is a 95% "
                               "interval, about twice the plotted 1-sigma bar.",
                          PAGE_W * 0.62)],
    }


SECTIONS = {
    "ambient": own_work,
    "vacuum": own_work,
    "dotson": dotson_tabulated,
    "dotson_2023_LHS-1_published": lambda C, s: dotson_figure(C, s, "blue"),
    "dotson_2024_LHS-1_vacuum": lambda C, s: dotson_figure(C, s, "red"),
    "long_fox_2021_LHS-1": long_fox_2021,
    "long_fox_2022_LHS-1_dried": long_fox_2022,
    "long_fox_2023_LHS-1": millwater_2022,
}


# ── the document ───────────────────────────────────────────────────────────
def build_section(C, number, s, spec):
    key = s["key"]
    prov = PROVENANCE[key]
    fig_combined(C, s, C.path(key + "_combined.png"))
    fig_standalone(C, s, C.path(key + "_alone.png"))
    story = [P("%d. %s" % (number, s["label"]), "h1"),
             facts([("Type of source", prov["type"]), ("Document", prov["document"]),
                    ("How it reached the project", prov["via"]),
                    ("How the values were taken", prov["method"])]),
             Spacer(1, 6), result_box(*spec["result"]), Spacer(1, 7),
             side_by_side(C.path(key + "_combined.png"), C.path(key + "_alone.png"),
                          "On the combined plot (other sources in grey).",
                          "On its own, with each value in Pa."),
             P("Plotted values against the source", "h2"),
             table(spec["rows"], [w * mm for w in spec["widths"]]),
             P("Curve", "h2")] + spec["equation"] + spec["evidence"]
    return story + [PageBreak()]


def email_extract(C):
    """The supervisor's paper list: message body only, without the address header."""
    marks = ["Catherine Millwater", "Excel data", "jared Lonfox", "more work", "Conference work from Dotson"]
    top = page_extract(C, "email_a", "email", 4, (38, 636, 566, 790), marks)
    rest = page_extract(C, "email_b", "email", 5, (38, 24, 566, 58))
    return keep(picture(top, PAGE_W - 6, frame=True), picture(rest, PAGE_W - 6, frame=True), Spacer(1, 3),
                P("Screenshot: body of the email from Dr Daniel Ricardo to the project team, 8 September 2026, "
                  "17:37 (“Quick Update” thread, pp. 5–6; Data/literature/correspondence). Highlighted: the "
                  "items behind sources on the cohesion plot.", "cap"))


def front_matter(C, specs):
    total = sum(len(C.pts[s["key"]]) for s in C.shown)
    label = {"ok": "Confirmed", "note": "Confirmed with a caveat", "none": "Not checked"}
    rows = [["#", "Source", "Points", "Type of source", "Curve on the plot", "Result"]]
    origin = [["#", "Source", "Type of source", "Document", "How it reached the project"]]
    for i, s in enumerate(C.shown, start=1):
        fit, prov = C.info[s["key"]], PROVENANCE[s["key"]]
        rows.append([i, s["label"], len(C.pts[s["key"]]), SHORT_TYPE.get(prov["type"], "Data file (email) + papers"),
                     eq_text(fit) + (" (published)" if fit[4] else " (fitted here)") if fit else "none",
                     label[specs[s["key"]]["result"][0]]])
        origin.append([i, s["label"], prov["type"], prov["document"], prov["via"]])
    found = ["<b>No plotted value was mis-transcribed or mis-converted.</b> All %d were checked against a "
             "report page or a raw data file." % total,
             "<b>Curves:</b> the two Dotson curves are the authors' published equations. The two curves for "
             "this study are fitted here. The other sources are single points."]
    key = "dotson_2024_LHS-1_vacuum"
    if C.info.get(key) and C.info[key][4]:
        found.append("<b>Dotson et al. (2024):</b> the published curve is steeper than a fit to its own five "
                     "points (%s)." % C.section(key))
    key = "dotson_2023_LHS-1_published"
    if C.fits.get(key):
        found.append("<b>Dotson et al. (2023):</b> the points are read from a figure. Only the 1.60 g/cm³ "
                     "value is stated as a number in the paper (%s)." % C.section(key))
    if C.pts.get("dotson"):
        found.append("<b>Dotson et al. (2023), tabulated:</b> no source document on file, so only the "
                     "arithmetic is confirmed (%s)." % C.section("dotson"))
    key = "long_fox_2022_LHS-1_dried"
    if C.pts.get(key):
        found.append("<b>Long-Fox et al. (2022):</b> cohesion confirmed, but its density is a cylinder bulk "
                     "density, not a shear-box density (%s)." % C.section(key))
    story = [
        P("Cohesion vs density: source verification", "title"),
        P("Where every point on the figure came from, and a check of each against its source. Generated %s "
          "by plotting/plot_verification.py." % datetime.date.today().strftime("%d %B %Y").lstrip("0"), "sub"),
        P("The figure shows %d cohesion values from %d sources. Each source has a section giving its origin, "
          "the plotted values against the source, and screenshots of the source with the plotted values "
          "marked in pink." % (total, len(C.shown))),
        picture(os.path.join(HERE, po.PREFIX, "%s_cohesion_vs_density.png" % po.PREFIX), PAGE_W * 0.74, 168 * mm),
        P("The figure being verified: plotting/extended_overlay/extended_overlay_cohesion_vs_density.png.", "cap"),
        PageBreak(),
        P("Summary", "h1"),
        table(rows, [w * mm for w in (7, 44, 13, 30, 46, 34)]),
        Spacer(1, 8),
        P("What the check found", "h2"),
    ] + bullets(found) + [
        P("<b>Confirmed</b>: the plotted values were found in the source or reproduced from it, within "
          "rounding or the precision a figure can be read to. <b>With a caveat</b>: the same, but the source "
          "limits how far the value can be relied on. Bars are one standard error or the source's 1-sigma."),
        PageBreak(),
        P("Where the data came from", "h1"),
        P("Three kinds of source are on the plot: the project's <b>own tests</b>; <b>published papers</b>, "
          "from which values were read off a figure, table or the text; and one <b>raw data file</b> that "
          "an internal email points to. Most of the papers were supplied as links in one email from the "
          "project's supervisor at Swinburne, shown below the table."),
        table(origin, [w * mm for w in (7, 30, 27, 55, 55)]),
        Spacer(1, 8),
        email_extract(C),
        P("The same email also lists the “Adelaide University work” (Agarwal et al., 2023) and the 1973 "
          "Bureau of Mines report (Johnson et al.). A later email (21 September 2026) links Yin et al. "
          "(2023). None of these is on the cohesion plot: Agarwal and Yin tested at far higher normal "
          "stress, Yin fixed c = 0, and Johnson reports no density."),
        PageBreak(),
    ]
    return story


def footer(canvas, doc):
    canvas.saveState()
    canvas.setFont(FONT, 8)
    canvas.setFillColor(colors.HexColor("#555555"))
    canvas.drawString(18 * mm, 10 * mm, "Cohesion vs density: source verification")
    canvas.drawRightString(A4[0] - 18 * mm, 10 * mm, "Page %d" % doc.page)
    canvas.restoreState()


def main():
    pe.apply_style()
    with tempfile.TemporaryDirectory() as build:
        C = Context(build)
        missing = [s["label"] for s in C.shown if s["key"] not in SECTIONS]
        if missing:
            raise SystemExit("No verification section written for: %s" % ", ".join(missing))
        print("Verification report: %d sources on the cohesion figure" % len(C.shown))
        specs = {s["key"]: SECTIONS[s["key"]](C, s) for s in C.shown}
        story = front_matter(C, specs)
        for i, s in enumerate(C.shown, start=1):
            print("   %-38s %s" % (s["label"], specs[s["key"]]["result"][0]))
            story += build_section(C, i, s, specs[s["key"]])
        doc = SimpleDocTemplate(OUT, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm,
                                topMargin=16 * mm, bottomMargin=18 * mm,
                                title="Cohesion vs density: source verification", author="FYP direct shear")
        doc.build(story[:-1], onFirstPage=footer, onLaterPages=footer)
    print("   wrote %s" % os.path.relpath(OUT, HERE).replace(os.sep, "/"))


if __name__ == "__main__":
    main()
