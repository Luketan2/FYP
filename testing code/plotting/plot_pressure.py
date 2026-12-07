"""Does chamber pressure affect shear strength or cohesion? Vacuum runs only.

x = mean chamber pressure during the run, (start + end) / 2, from the run log
written into each CSV header (# Pressure Start / # Pressure End). The bar on
each point spans start to end. The 4 Sept runs have only a start pressure (from
their notes) and are drawn as open markers with no bar.

Because the runs sit at different normal loads, each one is compared with the
vacuum failure envelope for its density:
  shear strength   peak tau as a percentage of the envelope at that load
  cohesion         per-run estimate c = tau - sigma * tan(phi), phi from the
                   density's vacuum envelope (exact for the 0 N runs)
A least-squares line per density, with its slope, R2 and p value.

Writes plotting/vacuum/vacuum_pressure_vs_strength.png and
       plotting/vacuum/vacuum_pressure_vs_cohesion.png

Usage:  python plot_pressure.py
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from scipy import stats

import plot_envelope as pe
import plot_curves as pc
import plot_findings as pf

DENSITIES = (1.5, 1.7)
COLOURS = {1.5: pe.SERIES_COLOURS[0], 1.7: pe.SERIES_COLOURS[1]}
MARKERS = {1.5: "o", 1.7: "s"}


def load_runs():
    out = []
    for spec in pf.export_runs():
        if spec["condition"] != "vacuum":
            continue
        rec = pf.run_record(spec)
        _, _, meta = pc.read_run(spec["path"])
        p0 = meta.get("Pressure Start"); p1 = meta.get("Pressure End")
        if p0 and p1:
            p0, p1 = float(p0.split()[0]), float(p1.split()[0]); logged = True
        elif rec["p_start"] is not None:
            p0 = p1 = rec["p_start"]; logged = False      # start pressure from the notes only
        else:
            continue
        rec.update(p_lo=min(p0, p1), p_hi=max(p0, p1), p_mean=(p0 + p1) / 2, logged=logged)
        out.append(rec)
    return out


def envelope(runs, d):
    g = [r for r in runs if r["density"] == d]
    return stats.linregress([r["sigma"] for r in g], [r["tau"] for r in g])


def sign(v):
    return "+" if v >= 0 else "−"


def trend(x, y):
    r = stats.linregress(x, y)
    return r


def plot(runs, key, ylabel, title, name, fmt_line):
    lines = []
    fig, ax, axeq = pe.figure_with_equation_panel(len(DENSITIES), plot_height=4.4)
    xs = np.linspace(2.0, 6.2, 50)
    for d in DENSITIES:
        g = [r for r in runs if r["density"] == d]
        x = np.array([r["p_mean"] for r in g]); y = np.array([r[key] for r in g])
        for r in g:
            ax.errorbar(r["p_mean"], r[key],
                        xerr=[[r["p_mean"] - r["p_lo"]], [r["p_hi"] - r["p_mean"]]] if r["logged"] else None,
                        fmt=MARKERS[d], ms=7, mew=1.4, color=COLOURS[d], ecolor=COLOURS[d], elinewidth=1.1, capsize=3,
                        mfc=COLOURS[d] if r["logged"] else "white", mec=COLOURS[d] if r["logged"] else COLOURS[d],
                        zorder=4)
        t = trend(x, y)
        ax.plot(xs, t.intercept + t.slope * xs, color=COLOURS[d], lw=1.8, ls="--", zorder=3)
        lines.append(fmt_line(d, t, len(x)))
    ax.axhline(0 if key == "c_run" else 100, color="black", lw=0.8, zorder=2)
    ax.set_xlim(2.0, 6.2)
    ax.set_xlabel(r"Mean chamber pressure during the run (mbar)")
    ax.set_ylabel(ylabel)
    pe.finish_axes(ax)
    pe.set_title(ax, title)
    handles = [Line2D([], [], color=COLOURS[d], marker=MARKERS[d], ls="--", lw=1.8, ms=7, mew=1.4,
                      label="%.1f g/cm$^3$" % d) for d in DENSITIES]
    handles.append(Line2D([], [], color="black", marker="o", ls="none", mfc="white", ms=7, mew=1.2,
                          label="Start pressure only (run notes)"))
    handles.append(Line2D([], [], color="black", marker="|", ls="none", ms=12, mew=1.2,
                          label="Bar: start to end of run"))
    ax.legend(handles=handles, loc="best", framealpha=1)
    pe.fill_equation_panel(axeq, lines, header="Least-squares trend per density")
    pe.save(fig, "vacuum", name)
    plt.close(fig)


def main():
    pe.apply_style()
    runs = load_runs()
    print("%d vacuum runs with pressure (%d logged start and end, %d start only)"
          % (len(runs), sum(r["logged"] for r in runs), sum(not r["logged"] for r in runs)))
    for d in DENSITIES:
        e = envelope(runs, d)
        for r in runs:
            if r["density"] == d:
                pred = e.intercept + e.slope * r["sigma"]
                r["rel"] = 100 * r["tau"] / pred
                r["c_run"] = 1000 * (r["tau"] - e.slope * r["sigma"])
        print("   %.1f g/cm3 envelope: c = %.0f Pa, phi = %.1f deg" % (d, e.intercept * 1000, np.degrees(np.arctan(e.slope))))

    def strength_line(d, t, n):
        return (r"%.1f g/cm$^3$:  $\tau$ / envelope = %.1f %s %.1f$p$  (%%, $p$ in mbar)    "
                r"R$^2$ = %.2f,  p = %.2f,  n = %d" % (d, t.intercept, sign(t.slope), abs(t.slope), t.rvalue ** 2, t.pvalue, n))

    def cohesion_line(d, t, n):
        return (r"%.1f g/cm$^3$:  c = %.0f %s %.0f$p$  (Pa, $p$ in mbar)    "
                r"R$^2$ = %.2f,  p = %.2f,  n = %d" % (d, t.intercept, sign(t.slope), abs(t.slope), t.rvalue ** 2, t.pvalue, n))

    plot(runs, "rel", "Peak shear strength, % of the density's envelope",
         "Chamber pressure vs shear strength, LHS-1 under vacuum", "pressure_vs_strength", strength_line)
    plot(runs, "c_run", r"Per-run cohesion $c = \tau - \sigma\tan\phi$ (Pa)",
         "Chamber pressure vs cohesion, LHS-1 under vacuum", "pressure_vs_cohesion", cohesion_line)
    for d in DENSITIES:
        g = [r for r in runs if r["density"] == d]
        for key, unit in (("rel", "%/mbar"), ("c_run", "Pa/mbar")):
            t = trend([r["p_mean"] for r in g], [r[key] for r in g])
            print("   %.1f %-5s slope %+.1f %s  R2 %.2f  p %.2f" % (d, key, t.slope, unit, t.rvalue ** 2, t.pvalue))


if __name__ == "__main__":
    main()
