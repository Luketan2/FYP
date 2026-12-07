"""Overlay check: this project's plotted values drawn straight on top of the
figures in the source reports.

For each report figure the same data is drawn three ways: the report's figure
as published, this project's values on axes stretched to the report's scale,
and the two laid one over the other (the report faded underneath). If the
values were transcribed correctly and the scales match, the pink gridlines
fall on the report's gridlines or tick marks and every pink marker and line
sits on the report's own.

Companion to plot_verification.py, which holds the axis positions of the
report figures (FIGURES) and the report-reading helpers used here. This
project's own tests have no report figure, so they do not appear.

Writes plotting/extended_overlay/cohesion_vs_density_overlay_check.pdf.

Usage:  python plot_verification_overlay.py
"""

import datetime
import os
import tempfile

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.platypus import PageBreak, SimpleDocTemplate, Spacer

import plot_envelope as pe
import plot_overlay as po
import plot_verification as pv

OUT = os.path.join(pv.HERE, po.PREFIX, "cohesion_vs_density_overlay_check.pdf")
OURS = pv.MARK                  # everything drawn by this project
FADE = 0.45                     # opacity of the report's figure under the overlay
TITLE = "Cohesion vs density: overlay check"


# ── one figure, three ways ─────────────────────────────────────────────────
def render(C, name, fig_key, draw, mode, width=6.6):
    """mode: 'report' (the figure alone), 'ours' (this project's values on the
    report's scale) or 'both' (ours over the faded report)."""
    spec = pv.FIGURES[fig_key]
    img = pv.figure_pixels(fig_key)[:spec.get("rows")]
    h, w = img.shape[:2]
    fig = plt.figure(figsize=(width, width * h / w))
    back = fig.add_axes([0, 0, 1, 1])
    back.set_xlim(0, w)
    back.set_ylim(h, 0)
    back.axis("off")
    if mode != "ours":
        back.imshow(img, interpolation="lanczos", alpha=1.0 if mode == "report" else FADE)
    if mode != "report":
        (x0, x1, dx), (y0, y1, dy) = spec["axes"]
        left, bottom = pv.to_pixels(fig_key, x0, y0)
        right, top = pv.to_pixels(fig_key, x1, y1)
        # an axes laid exactly over the report's: same limits, same place on the page
        ax = fig.add_axes([left / w, 1 - bottom / h, (right - left) / w, (bottom - top) / h])
        ax.patch.set_alpha(0)
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
        ax.set_xticks(np.arange(x0, x1 + dx / 2, dx))
        ax.set_yticks(np.arange(y0, y1 + dy / 2, dy))
        ax.grid(True, color=OURS, linewidth=0.5, alpha=0.55)
        ax.tick_params(colors=OURS, length=4, width=0.8, labelsize=13,
                       labelbottom=mode == "ours", labelleft=mode == "ours")
        for side in ax.spines.values():
            side.set_color(OURS)
            side.set_linewidth(0.9)
        draw(ax)
    out = C.path("%s_%s.png" % (name, mode))
    fig.savefig(out, dpi=230)
    plt.close(fig)
    return out


def points(ax, x, y, marker, err=None, size=8.5):
    """This project's markers: see-through, so the report's show underneath."""
    if err is not None:
        ax.errorbar(x, y, yerr=err, fmt="none", ecolor=OURS, elinewidth=2.6, capsize=5.5, capthick=1.6,
                    alpha=0.45, zorder=4, clip_on=False)
    ax.plot(x, y, marker, markersize=size, markerfacecolor=OURS, markeredgecolor=OURS, alpha=0.5,
            linestyle="none", zorder=5, clip_on=False)


def line(ax, x, y):
    ax.plot(x, y, color=OURS, linewidth=3.2, alpha=0.4, solid_capstyle="butt", zorder=3)


# ── what this project plots, per report figure ─────────────────────────────
def cohesion_series(C, keys):
    """Cohesion points, bars and plotted curve of each source, as on the combined plot."""
    def draw(ax):
        for key in keys:
            s = next(s for s in C.shown if s["key"] == key)
            es, fit = C.pts[key], C.fits[key]
            d = np.array([e["dens"] for e in es])
            err = np.array([pv.se_pa(e) for e in es])
            points(ax, d, [pv.c_pa(e) for e in es], s["marker"], err if np.isfinite(err).all() else None)
            if fit:
                xs = np.linspace(d.min() - 0.03, d.max() + 0.03, 150)
                line(ax, xs, fit[0] * np.exp(fit[1] * xs))
    return draw


def envelope(C, key, upto):
    """The tests behind a cohesion point (where this project has them), the
    Mohr-Coulomb line, and its intercept: the plotted cohesion, in kPa."""
    e = C.pts[key][0]

    def draw(ax):
        if e["x"] is not None:
            points(ax, e["x"], e["y"], "o", size=7.5)
        xs = np.array([0.0, upto])
        line(ax, xs, e["c"] + e["b"] * xs)
        points(ax, [0], [e["c"]], "D", size=8)
    return draw


def pages(C):
    """(heading, figure key, draw, what is drawn, what to look for) per report figure."""
    out = []
    dotson = [k for k in ("dotson_2023_LHS-1_published", "dotson_2024_LHS-1_vacuum") if C.pts.get(k)]
    if dotson:
        out.append(("Dotson et al. (2024), Fig. 1", "dotson_fig1", cohesion_series(C, dotson),
                    "The Dotson et al. (2023) atmosphere points (triangles) and the Dotson et al. (2024) "
                    "vacuum points (plus signs, with their bars), and the curve plotted for each.",
                    "Each pink marker should cover a blue circle or red triangle, each pink bar should end "
                    "where the report's error bar ends, and each pink band should lie along the report's "
                    "dotted curve."))
    if C.pts.get("dotson_2023_LHS-1_published"):
        out.append(("Dotson et al. (2023), Fig. 4", "dotson23_fig4",
                    cohesion_series(C, ["dotson_2023_LHS-1_published"]),
                    "The Dotson et al. (2023) points and the curve plotted for them, on the original "
                    "paper's figure. The figure also shows the paper's other simulants, which are not "
                    "plotted in this project.",
                    "The five pink triangles should cover the LHS-1 markers at 1.4, 1.5, 1.6, 1.7 and 1.8 "
                    "g/cm³, and the pink band should lie along the dotted curve labelled LHS-1."))
    key = "long_fox_2021_LHS-1"
    if C.pts.get(key):
        out.append(("Long-Fox et al. (2021), Fig. 1", "lf21_fig1", envelope(C, key, 0.485),
                    "Only c and φ are taken from this report, so what is drawn is the line they define, "
                    "τ = c + σ tan φ, and its intercept (diamond), which is the plotted cohesion.",
                    "The pink band should lie along the report's red dashed LHS-1 line, and the diamond on "
                    "the red square at zero normal stress."))
    key = "long_fox_2022_LHS-1_dried"
    if C.pts.get(key):
        out.append(("Long-Fox et al. (2022), Fig. 4", "lf22_fig4", envelope(C, key, 0.7),
                    "The 35 digitised tests (circles), the line fitted to them here, and its intercept "
                    "(diamond), which is the plotted cohesion.",
                    "Every black marker should be covered by a pink circle, the pink band should lie along "
                    "the report's dotted best-fit line, and the diamond on the report's cohesion triangle."))
    key = "long_fox_2023_LHS-1"
    if C.pts.get(key):
        what = ("The 35 workbook tests (circles), the line fitted to them here, and its intercept "
                "(diamond), which is the plotted cohesion.")
        out.append(("Millwater et al. (2022), LHS-1 figure", "mw22_fig1", envelope(C, key, 0.7), what,
                    "Every black marker should be covered by a pink circle and the pink band should lie "
                    "along the report's dashed LHS-1 line. The red series is LHS-1D, which is not used."))
        out.append(("Long-Fox et al. (2023), Fig. 7 (left panel)", "lf23_fig7", envelope(C, key, 0.7), what,
                    "The same tests as published in the journal paper: every black triangle in the left "
                    "panel should be covered by a pink circle and the pink band should lie along the blue "
                    "Mohr-Coulomb line. The right panel is LMS-1, which is not used."))
    return out


# ── the document ───────────────────────────────────────────────────────────
def footer(canvas, doc):
    canvas.saveState()
    canvas.setFont(pv.FONT, 8)
    canvas.setFillColor(colors.HexColor("#555555"))
    canvas.drawString(18 * mm, 10 * mm, TITLE)
    canvas.drawRightString(A4[0] - 18 * mm, 10 * mm, "Page %d" % doc.page)
    canvas.restoreState()


def main():
    pe.apply_style()
    with tempfile.TemporaryDirectory() as build:
        C = pv.Context(build)
        todo = pages(C)
        print("Overlay check: %d report figures" % len(todo))
        story = [
            pv.P(TITLE, "title"),
            pv.P("This project's plotted values laid over the figures in the source reports. Generated %s by "
                 "plotting/plot_verification_overlay.py."
                 % datetime.date.today().strftime("%d %B %Y").lstrip("0"), "sub"),
            pv.P("Each page takes one figure from a source report and shows it three ways: the figure as "
                 "published; this project's values drawn alone on axes stretched to the report's scale; and "
                 "the two laid one over the other, with the report's figure faded underneath."),
            pv.P("Everything drawn by this project is pink and see-through. The pink grid is this project's "
                 "axis, at the report's tick values. <b>Where the pink gridlines fall on the report's "
                 "gridlines or tick marks, the two scales match</b>; the markers and lines can then be "
                 "compared directly. A pink marker that sits off the report's marker would be a value that "
                 "was transcribed wrongly."),
            pv.P("The points and curves are taken from the same code that draws the combined cohesion vs "
                 "density plot, so this checks the figure as it currently stands. This project's own ambient "
                 "and vacuum tests have no report figure to lay them over and are not included; neither are "
                 "sources that are not on the cohesion plot."),
            pv.P("Figures checked", "h2"),
        ] + pv.bullets(["%s" % t[0] for t in todo]) + [PageBreak()]
        for i, (heading, fig_key, draw, what, look) in enumerate(todo, start=1):
            name = "p%d" % i
            report, ours, both = (render(C, name, fig_key, draw, m) for m in ("report", "ours", "both"))
            story += [
                pv.P("%d. %s" % (i, heading), "h1"),
                pv.P("<b>Drawn in pink:</b> " + what),
                pv.P("<b>What to look for:</b> " + look),
                Spacer(1, 4),
                pv.side_by_side(report, ours, "The report's figure, as published.",
                                "This project's values alone, on axes stretched to the report's scale."),
                pv.shot(both, "Overlaid: this project's values over the report's figure (faded).",
                        pv.PAGE_W, 128 * mm),
                PageBreak(),
            ]
            print("   %s" % heading)
        doc = SimpleDocTemplate(OUT, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm,
                                topMargin=16 * mm, bottomMargin=18 * mm, title=TITLE, author="FYP direct shear")
        doc.build(story[:-1], onFirstPage=footer, onLaterPages=footer)
    print("   wrote %s" % os.path.relpath(OUT, pv.HERE).replace(os.sep, "/"))


if __name__ == "__main__":
    main()
