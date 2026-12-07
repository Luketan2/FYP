"""Mohr-Coulomb parameters of this study as a report table, styled like the
tables in Dotson et al. (2023), but with the bold caption below: full grid, bold header,
merged cells, and every value given as value +/- error.

One row per test condition, grouped by density (merged down the first column)
so each density's ambient and vacuum results sit together. Every density lists
both conditions; one that was not tested says so across its value columns.

The values are computed from the combined GUI export through plot_envelope's
run selection (applied loads up to 2.2 N, excluded runs left out), so they are
the same fits as the figures: error = one standard error of the envelope
intercept (c) and of the friction angle (delta method).

Also draws two plain property tables in the same style (Moon and Earth
properties; LHS-1 mineralogy).

Writes plotting/tables/mohr_coulomb_parameters.png, moon_earth_properties.png
and lhs1_composition.png.

Usage:  python plot_table.py
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

import plot_envelope as pe

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(HERE, "tables")

CAPTION = ""       # no caption under the tables: they are captioned in the report
NOTE = ""          # optional line under the caption
NOT_TESTED = "Not tested"

EXPORT = os.path.join(HERE, "combined", "envelope_combined.csv")


def table_rows():
    """(condition, density, c Pa, c SE Pa, phi deg, phi SE deg) from the same
    runs as the figures: plot_envelope's selection (up to 2.2 N, excluded runs
    left out) of the combined export."""
    runs = pe.selected_runs(pe.read_sections(EXPORT)["SHEAR STRESS VS NORMAL STRESS - SELECTED RUNS"])
    phi = {(g["cond"], g["dens"]): g for g in pe.friction_groups(runs)}
    rows = []
    for g in pe.cohesion_groups(runs):
        if not g["Cohesion c (kPa)"]:
            continue
        cond, dens = g["Condition"], round(float(g["Density (g/cm3)"]), 2)
        f = phi[(cond, dens)]
        rows.append((cond.capitalize(), dens, 1000 * pe.fnum(g, "Cohesion c (kPa)"),
                     1000 * pe.fnum(g, "c Std Error (kPa)"), f["phi"], f["se_phi"]))
    return rows


# condition, density (g/cm3), c (Pa), c error (Pa), phi (deg), phi error (deg)
ROWS = table_rows()
CONDITIONS = ["Ambient", "Vacuum"]

DENSITY_HEAD = "Density,\n" + r"$\rho$ (g/cm$^3$)"
COHESION_HEAD = r"Cohesion, $c$ (Pa)"
FRICTION_HEAD = r"Friction angle, $\varphi$ (deg)"
FONT, LW = 9.5, 0.7

# ── plain tables: header row, then one row per property ────────────────────
# Moon surface pressure is p = n k T from the molecule counts and the day and
# night mean temperatures in the rows above it (5.2e-11 Pa = 5.2e-16 bar at 380 K,
# 3.3e-10 Pa = 3.3e-15 bar at 120 K); Earth is standard sea-level pressure.
MOON_EARTH = {
    "name": "moon_earth_properties",
    "caption": "",
    "widths": [2.55, 2.25, 1.6],
    "rows": [
        ("Property", "Moon", "Earth"),
        ("Mass (kg)", r"7.353 × 10$^{22}$", r"5.976 × 10$^{24}$"),
        ("Mean density (g/cm$^3$)", "3.34", "5.517"),
        ("Gravity at equator (m/s$^2$)", "1.62", "9.81"),
        ("Escape velocity at equator (km/s)", "2.38", "11.2"),
        ("Mean surface temperature (°C)", "107 day; −153 night", "22"),
        ("Temperature extremes (°C)", "−233 to 123", "−89 to 58"),
        ("Atmosphere (molecules/cm$^3$)", r"~10$^{4}$ day; 2 × 10$^{5}$ night", r"2.5 × 10$^{19}$"),
        ("Mean surface pressure (bar)", r"~5 × 10$^{-16}$ day; 3 × 10$^{-15}$ night", "1.013"),
    ],
}
LHS1_COMPOSITION = {
    "name": "lhs1_composition",
    "caption": "",
    "widths": [1.75, 1.4],
    "rows": [
        ("Component", "LHS-1 (wt.%)"),
        ("Anorthosite", "74.4"),
        ("Glass-rich basalt", "24.7"),
        ("Ilmenite", "0.4"),
        ("Olivine", "0.3"),
        ("Pyroxene", "0.2"),
    ],
}


def c_text(r):
    return "%.1f ± %.1f" % (r[2], r[3])


def phi_text(r):
    return "%.2f ± %.2f" % (r[4], r[5])


def lookup(cond, dens):
    return next((r for r in ROWS if r[0] == cond and r[1] == dens), None)


# ── layout: column widths, row heights (inches) and the cells ─────────────
# a cell is (first row, last row, first col, last col, text, bold)
def grouped():
    dens = sorted({r[1] for r in ROWS})
    widths = [1.15, 1.0, 1.6, 1.75]
    cells = [(0, 0, 0, 0, DENSITY_HEAD, True), (0, 0, 1, 1, "Condition", True),
             (0, 0, 2, 2, COHESION_HEAD, True), (0, 0, 3, 3, FRICTION_HEAD, True)]
    i = 1
    for d in dens:
        cells.append((i, i + len(CONDITIONS) - 1, 0, 0, "%.2f" % d, False))
        for cond in CONDITIONS:
            r = lookup(cond, d)
            cells.append((i, i, 1, 1, cond, False))
            if r:
                cells += [(i, i, 2, 2, c_text(r), False), (i, i, 3, 3, phi_text(r), False)]
            else:
                cells.append((i, i, 2, 3, NOT_TESTED, False))
            i += 1
    heights = [0.42] + [0.28] * (i - 1)
    return widths, heights, cells


def plain(spec):
    """Header row in bold, every other cell plain, no merging."""
    cells = [(i, i, j, j, text, i == 0) for i, row in enumerate(spec["rows"]) for j, text in enumerate(row)]
    heights = [0.34] + [0.28] * (len(spec["rows"]) - 1)
    return spec["widths"], heights, cells



# ── drawing ────────────────────────────────────────────────────────────────
def draw(widths, heights, cells, caption=CAPTION, note=NOTE):
    width, height = sum(widths), sum(heights)
    cap_h, note_h, pad = 0.42 if caption else 0.0, 0.40 if note else 0.0, 0.08
    fig = plt.figure(figsize=(width + 2 * pad, height + cap_h + note_h + 2 * pad))
    # one axes covering the figure, in inches from the table's top-left corner
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(-pad, width + pad)
    ax.set_ylim(height + cap_h + note_h + pad, -pad)
    ax.axis("off")
    if caption:
        ax.text(width / 2, height + 0.12, caption, ha="center", va="top", fontsize=FONT,
                fontweight="bold", wrap=True)

    xs = [sum(widths[:i]) for i in range(len(widths) + 1)]
    ys = [sum(heights[:i]) for i in range(len(heights) + 1)]
    line = dict(color="black", linewidth=LW, solid_capstyle="projecting")
    # each cell draws its own border, so merged cells come out without inner lines
    for r0, r1, c0, c1, text, bold in cells:
        x0, x1, y0, y1 = xs[c0], xs[c1 + 1], ys[r0], ys[r1 + 1]
        ax.plot([x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0], **line)
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, text, ha="center", va="center", fontsize=FONT,
                fontweight="bold" if bold else "normal", linespacing=1.25)

    if note:
        ax.text(0, height + cap_h + note_h / 2, note, ha="left", va="center", fontsize=FONT - 1.5,
                style="italic", wrap=True)
    return fig


def main():
    pe.apply_style()
    plt.rcParams["axes.grid"] = False
    os.makedirs(OUT_DIR, exist_ok=True)
    tables = [("mohr_coulomb_parameters", draw(*grouped()))]
    tables += [(spec["name"], draw(*plain(spec), caption=spec["caption"], note=""))
               for spec in (MOON_EARTH, LHS1_COMPOSITION)]
    for name, fig in tables:
        out = os.path.join(OUT_DIR, "%s.png" % name)
        # fitted to what is drawn, so a caption that wraps is never cut off
        fig.savefig(out, dpi=300, bbox_inches="tight", pad_inches=0.06)
        print("   wrote %s" % os.path.relpath(out, HERE).replace(os.sep, "/"))
        plt.close(fig)


if __name__ == "__main__":
    main()
