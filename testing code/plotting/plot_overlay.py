"""Extended overlay: this study against every literature source on one set of axes.

Built for adding papers over time. Each source is one CSV in
plotting/extended_overlay/sources/ -- drop a new file in and re-run. Two kinds:

Test data (one row per test, or per mean where that is all a paper gives):

    # label: Author et al. (Year)          legend text (required)
    # simulant: LHS-1                      shown in the summary table
    # condition: ambient                   ambient, vacuum, dry, ... (vacuum = open markers)
    # pool_densities: no                   yes = one envelope at the mean density,
    #                                      for sources whose density was measured per
    #                                      test rather than set (default no: group by
    #                                      density rounded to 0.01 g/cm3)
    # density: unknown                     the paper gives no density: leave the column
    #                                      blank; drawn grey, kept off the density plots
    # density_note: how the density was obtained, if not measured in the shear box
    # intercept: zero                      fit through the origin (c = 0), only where the
    #                                      paper did so, to reproduce its reported phi
    # cohesion_fit: 0.4483, 4.4625         the paper's own c = A exp(B rho) in Pa: drawn
    #                                      on the cohesion figure in place of a fit made
    #                                      here to the points
    # condition_detail: pressure, drying, humidity...  (shown in the explorer)
    # pressure_mbar: atmospheric           test pressure in mbar: "atmospheric", one value,
    #                                      or "low, high" for a range (e.g. 2.7e-9, 1.1e-8)
    # pressure_note: 160-170 mTorr         the pressure as the paper states it
    # moisture: 0.095 wt% (gravimetric)    water content or drying treatment, short
    #                                      ("Not reported" if the paper says nothing)
    # moisture_note: humidity, storage...  longer moisture detail (shown in the explorer)
    # origin: where the numbers came from  (table/figure number, file)
    # ref: 12                              reference number in the report, shown after the
    #                                      legend entry as [12]; until it is given, a red [?]
    # notes: anything else (may continue on further "#" lines)
    # colour: #hex / marker: D             optional: pin the style (otherwise styles are
    #                                      handed out in file-name order)
    Density (g/cm3),Normal Stress (kPa),Shear Strength (kPa)
    1.50,0.10,0.41

Reported parameters only (papers that give c and phi but no usable test points):

    # type: parameters
    # stress_range: 0.1-0.5                optional: draws the envelope over this range
    Density (g/cm3),Cohesion (Pa),Cohesion Error (Pa),Friction Angle (deg),Friction Error (deg)
    1.39,301,13,45.3,2.4

Alongside the sources folder, this study (ambient and vacuum GUI exports) is
always included.

Writes plotting/extended_overlay/extended_overlay_<figure>.png:
    failure_envelopes     tau vs sigma over this study's stress range; colour =
                          density, marker/line = source (sources tested only at
                          much higher stress are left to the log-log figure)
    failure_envelopes_log every source on log-log axes, whatever its stress range
    cohesion_vs_density   c per envelope, +/- SE of intercept, and per source the
                          published c(rho) where the paper gives one, else an
                          exp fit made here
    friction_vs_density   phi per envelope, +/- SE by the delta method, linear fit
    (on both density figures every source is labelled ambient or vacuum, and
    fits are solid for ambient, dashed for vacuum)
and extended_overlay_summary.csv, one row per envelope, and
literature_explorer.html: every source switchable on and off, by condition,
simulant and density, with the same four plots (template:
plotting/literature_explorer_template.html).

Usage:  python plot_overlay.py
"""

import csv
import datetime
import glob
import io
import json
import os
import re

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patheffects as patheffects
from matplotlib.cm import ScalarMappable
from matplotlib.colors import Normalize, LinearSegmentedColormap
from matplotlib.lines import Line2D

import plot_envelope as pe

HERE = os.path.dirname(os.path.abspath(__file__))
PREFIX = "extended_overlay"
SOURCES_DIR = os.path.join(HERE, PREFIX, "sources")

# fixed looks for the built-in sources; files in sources/ are styled in
# file-name order (pin one with "# colour:" / "# marker:" in its header)
BUILTIN_STYLE = {
    "ambient": {"colour": "#1F4E9C", "marker": "o", "line": "-"},
    "vacuum":  {"colour": "#C00000", "marker": "s", "line": "--"},
}
CYCLE_COLOURS = ["#217346", "#7030A0", "#BF8F00", "#00808C", "#A0522D", "#D6336C",
                 "#5B9BD5", "#8C8C00", "#E07B39", "#6B4C9A"]
CYCLE_MARKERS = ["D", "v", "P", "X", "h", "<", ">", "*", "p", "d"]
CYCLE_LINES = [":", (0, (6, 2, 1, 2, 1, 2)), (0, (8, 3)), (0, (1, 3)), (0, (4, 1, 1, 1))]
NO_DENSITY = "#8A8A8A"          # sources that report no density

# density colour scale for the envelope figures: viridis without its pale end,
# which disappears against the white ground
DENSITY_CMAP = LinearSegmentedColormap.from_list(
    "dens", plt.get_cmap("viridis")(np.linspace(0.0, 0.88, 256)))


# ── loading ────────────────────────────────────────────────────────────────
def read_source_file(path):
    meta, body, last = {}, [], None
    for line in open(path, encoding="utf-8-sig"):
        if line.startswith("#"):
            text = line[1:].strip()
            key, sep, val = text.partition(":")
            if sep and key.strip().replace("_", "").isalnum() and " " not in key.strip():
                last = key.strip().lower()
                meta[last] = val.strip()
            elif last and text:
                meta[last] += " " + text          # continuation line
        elif line.strip():
            body.append(line)
    return meta, list(csv.DictReader(io.StringIO("".join(body))))


def num(row, key):
    v = pe.fnum(row, key)
    return v if v is not None else float("nan")


ATMOSPHERIC_MBAR = 1013.25


def parse_pressure(text):
    """'atmospheric' | '5.9' | '2.3, 5.9' -> (low, high, atmospheric) in mbar."""
    text = (text or "").strip().lower()
    if not text:
        return None
    if text.startswith("atm"):
        return (ATMOSPHERIC_MBAR, ATMOSPHERIC_MBAR, True)
    vals = [float(v) for v in text.split(",")]
    return (min(vals), max(vals), False)


THIS_WORK_ENV = {
    "ambient": {"pressure": parse_pressure("atmospheric"), "pressure_note": "",
                "moisture": "Not measured",
                "moisture_note": "LHS-1 as received; 21-22 C. Drying and humidity were not recorded."},
    "vacuum": {"pressure": parse_pressure("2.3, 5.9"),
               "pressure_note": "Chamber pressure at the start of each run, from the run notes "
                                "(2.3-5.9 mbar); it fell further during some runs.",
               "moisture": "Not measured",
               "moisture_note": "LHS-1 as received, not baked; outgassed only during pump-down "
                                "(one run held 28 min before starting)."},
}


# Both conditions come from the combined GUI export (stepper ripple removed on
# the marked runs), through the same run selection as plot_envelope: up to the
# 2.2 N load the vacuum tests reached, with pe.EXCLUDE_RUNS left out.
THIS_WORK_EXPORT = os.path.join("combined", "envelope_combined.csv")


def this_work(prefix, cond):
    path = os.path.join(HERE, THIS_WORK_EXPORT)
    if not os.path.exists(path):
        return None
    runs = pe.read_sections(path).get("SHEAR STRESS VS NORMAL STRESS - SELECTED RUNS", [])
    keep = [r for r in pe.selected_runs(runs)
            if (r.get("Condition") or "").strip() == cond and pe.fnum(r, "Density (g/cm3)") > 0]
    if not keep:
        return None
    rho = np.array([round(pe.fnum(r, "Density (g/cm3)"), 2) for r in keep])
    sig = np.array([pe.fnum(r, "Normal Stress (kPa)") for r in keep])
    tau = np.array([pe.fnum(r, "Peak Shear Stress (kPa)") for r in keep])
    detail = {"ambient": "Laboratory atmosphere",
              "vacuum": "Vacuum chamber, about 2-6 mbar at the start of each run (run notes)"}[cond]
    return {"key": prefix, "label": "This study, %s" % cond, "simulant": "LHS-1",
            "condition": cond, "condition_detail": detail, "kind": "tests", "pool": False,
            "origin": "Direct Shear GUI export, plotting/%s" % THIS_WORK_EXPORT.replace(os.sep, "/"),
            "notes": "60 x 60 mm box; runs marked In Envelope in the export, applied loads up to "
                     "2.2 N, excluded runs left out.",
            "rho": rho, "sig": sig, "tau": tau, **THIS_WORK_ENV[cond], **BUILTIN_STYLE[prefix]}


def load_sources():
    sources = [s for s in (this_work("ambient", "ambient"), this_work("vacuum", "vacuum")) if s]
    for i, path in enumerate(sorted(glob.glob(os.path.join(SOURCES_DIR, "*.csv")))):
        meta, rows = read_source_file(path)
        src = {
            "key": os.path.splitext(os.path.basename(path))[0],
            "label": meta.get("label") or os.path.basename(path),
            "simulant": meta.get("simulant", ""),
            "condition": (meta.get("condition") or "ambient").lower(),
            "pool": (meta.get("pool_densities") or "").lower() in ("yes", "true", "1"),
            "density_known": (meta.get("density") or "").lower() != "unknown",
            "density_note": meta.get("density_note", ""),
            "condition_detail": meta.get("condition_detail", ""),
            "pressure": parse_pressure(meta.get("pressure_mbar")),
            "pressure_note": meta.get("pressure_note", ""),
            "moisture": meta.get("moisture", ""),
            "moisture_note": meta.get("moisture_note", ""),
            "origin": meta.get("origin", ""),
            "ref": (meta.get("ref") or "").strip(),
            "notes": meta.get("notes", ""),
            "zero_intercept": (meta.get("intercept") or "").lower() in ("zero", "0", "origin"),
            "colour": meta.get("colour") or CYCLE_COLOURS[i % len(CYCLE_COLOURS)],
            "marker": meta.get("marker") or CYCLE_MARKERS[i % len(CYCLE_MARKERS)],
            "line": CYCLE_LINES[i % len(CYCLE_LINES)],
            "stress_range": None,
            "cohesion_fit": None,
        }
        if meta.get("cohesion_fit"):
            # kept as written, so the figure quotes the paper's own digits
            src["cohesion_fit"] = tuple(v.strip() for v in meta["cohesion_fit"].split(","))[:2]
        if meta.get("stress_range"):
            lo, _, hi = meta["stress_range"].partition("-")
            src["stress_range"] = (float(lo), float(hi))
        if (meta.get("type") or "").lower() == "parameters":
            src["kind"] = "parameters"
            src["params"] = [(num(r, "Density (g/cm3)"), num(r, "Cohesion (Pa)"),
                              num(r, "Cohesion Error (Pa)"), num(r, "Friction Angle (deg)"),
                              num(r, "Friction Error (deg)")) for r in rows]
            src["rho"] = np.array([p[0] for p in src["params"]])
            if not src["params"]:
                print("   skipped %s: no data rows" % os.path.basename(path))
                continue
        else:
            src["kind"] = "tests"
            rho = np.array([num(r, "Density (g/cm3)") for r in rows])
            sig = np.array([num(r, "Normal Stress (kPa)") for r in rows])
            tau = np.array([num(r, "Shear Strength (kPa)") for r in rows])
            ok = np.isfinite(sig) & np.isfinite(tau) & (np.isfinite(rho) | (not src["density_known"]))
            src.update(rho=rho[ok], sig=sig[ok], tau=tau[ok])
            if not ok.any():
                print("   skipped %s: no data rows" % os.path.basename(path))
                continue
        sources.append(src)
    return sources


# ── one Mohr-Coulomb envelope per (source, density) ────────────────────────
def envelopes(src):
    if src["kind"] == "parameters":
        out = []
        for d, c, ce, phi, pe_ in src["params"]:
            if not np.isfinite(phi):
                continue
            out.append({"dens": d, "n": None, "x": None, "y": None,
                        "c": c / 1000.0 if np.isfinite(c) else float("nan"),
                        "se_c": ce / 1000.0 if np.isfinite(ce) else float("nan"),
                        "b": float(np.tan(np.radians(phi))), "phi": phi, "se_phi": pe_,
                        "r2": float("nan"), "rho_spread": (d, d)})
        return out

    rho, sig, tau = src["rho"], src["sig"], src["tau"]
    if src["pool"] or not src.get("density_known", True):
        dens = float(np.nanmean(rho)) if np.isfinite(rho).any() else float("nan")
        groups = [(dens, np.ones(len(sig), bool))]
    else:
        keys = np.round(rho, 2)
        groups = [(float(d), keys == d) for d in sorted(set(keys))]
    out = []
    for dens, m in groups:
        x, y = sig[m], tau[m]
        if len(set(np.round(x, 6))) < 2:
            continue
        n = len(x)
        if src.get("zero_intercept"):
            # the authors' own fit: tau = sigma tan(phi), no cohesion term
            b = float((x * y).sum() / (x * x).sum())
            a, se_a = 0.0, float("nan")
            resid = y - b * x
            r2 = 1 - (resid ** 2).sum() / ((y - y.mean()) ** 2).sum()
            se_b = np.sqrt((resid ** 2).sum() / (n - 1)) / np.sqrt((x * x).sum()) if n > 1 else float("nan")
        else:
            a, b, r2, se_a = pe.ols(x, y)
            if n > 2:
                resid = y - (a + b * x)
                se_b = np.sqrt((resid ** 2).sum() / (n - 2)) / np.sqrt(((x - x.mean()) ** 2).sum())
            else:
                se_b = float("nan")
        spread = ((float(np.nanmin(rho[m])), float(np.nanmax(rho[m])))
                  if np.isfinite(rho[m]).any() else (float("nan"), float("nan")))
        out.append({"dens": dens, "n": n, "x": x, "y": y, "c": a, "se_c": se_a, "b": b,
                    "phi": np.degrees(np.arctan(b)), "se_phi": np.degrees(se_b / (1 + b ** 2)),
                    "r2": r2, "rho_spread": spread})
    return out


def stress_span(src, env):
    """(lowest, highest) normal stress a source's envelopes cover, or None."""
    spans = []
    for e in env[src["key"]]:
        if e["x"] is not None:
            spans.append((float(e["x"].min()), float(e["x"].max())))
        elif src.get("stress_range"):
            spans.append(src["stress_range"])
    if not spans:
        return None
    return min(s[0] for s in spans), max(s[1] for s in spans)


def own_stress_limit(sources, env):
    """Upper edge of this study's stress window; sources starting above it are
    'far higher stress' for the envelope and cohesion figures."""
    own = [stress_span(s, env)[1] for s in sources if s["key"] in ("ambient", "vacuum")
           and stress_span(s, env)]
    return 1.1 * max(own) if own else None


def marker_style(src):
    vac = src["condition"] == "vacuum"
    return {"marker": src["marker"], "markerfacecolor": "white" if vac else src["colour"],
            "markeredgecolor": src["colour"] if vac else "black",
            "markeredgewidth": 1.0 if vac else 0.6}


# ── condition convention on the density figures ────────────────────────────
# On the cohesion and friction figures colour identifies the source, so the
# line says the test condition, as the markers do (filled ambient, open
# vacuum): ambient solid, vacuum dotted. "Ambient" is atmospheric pressure,
# whether or not the sample was dried. The envelope figures keep a line style
# per source: there colour is density, and the line is all that tells sources apart.
CONDITION_LINE = {"ambient": "-", "vacuum": ":"}


def pressure_condition(s):
    return "vacuum" if category(s["condition"]) == "vacuum" else "ambient"


def condition_line(s):
    return CONDITION_LINE[pressure_condition(s)]


def condition_label(s):
    """The label with its condition stated: 'Dotson et al. (2023)' ->
    'Dotson et al. (2023), ambient'; 'Long-Fox et al. (2022), oven-dried' ->
    'Long-Fox et al. (2022), ambient, oven-dried'."""
    label, cond = s["label"], pressure_condition(s)
    if re.search(r"\b(ambient|vacuum)\b", label, re.I):
        return label
    year = re.search(r"\(\d{4}\)", label)
    if year:
        return label[:year.end()] + ", " + cond + label[year.end():]
    return label + ", " + cond


# ── reference numbers after the legend entries ─────────────────────────────
REF_PENDING = "#E00000"         # placeholder [?]: the report's number is not known yet


def ref_tag(s):
    """'[12]' for a literature source, '[?]' until its file gives '# ref:'; none for this study."""
    return "" if s["key"] in ("ambient", "vacuum") else "[%s]" % (s.get("ref") or "?")


def legend_label(s, extra=""):
    """Legend text, with room left after it for the reference number."""
    tag = ref_tag(s)
    return s["label"] + extra + " " * (2 * len(tag) + 1 if tag else 0)


def tag_legend(ax, sources, extra=lambda s: ""):
    """Write each source's reference number after its legend entry, in red while
    it is still a placeholder. A legend entry is one colour, so it is drawn on top."""
    tags = {legend_label(s, extra(s)): (ref_tag(s), bool(s.get("ref"))) for s in sources}
    for text in ax.get_legend().get_texts():
        tag, known = tags.get(text.get_text(), ("", False))
        if tag:
            ax.annotate(tag, xy=(1, 0.5), xycoords=text, ha="right", va="center",
                        fontsize=text.get_fontsize(), fontweight="normal" if known else "bold",
                        color="black" if known else REF_PENDING, annotation_clip=False, zorder=7)


def params_note(s):
    return "  (reported c, $\\varphi$)" if s["kind"] == "parameters" else ""


def source_handles(sources):
    """Legend for the envelope figures, where colour means density: each source
    is shown by its marker and line style alone, in neutral grey. A source with
    reported parameters only is drawn as a line, so its entry has no marker."""
    out = []
    for s in sources:
        params = s["kind"] == "parameters"
        out.append(Line2D([], [], color="black", linestyle=s["line"], linewidth=1.2,
                          marker="none" if params else s["marker"], markersize=6,
                          markeredgecolor="black", markeredgewidth=0.7,
                          markerfacecolor="white" if s["condition"] == "vacuum" else "#9A9A9A",
                          label=legend_label(s, params_note(s))))
    return out


# ── figure 1: every envelope ───────────────────────────────────────────────
def density_norm(sources, env):
    all_d = [e["dens"] for s in sources for e in env[s["key"]] if np.isfinite(e["dens"])]
    lo, hi = min(all_d), max(all_d)
    return Normalize(lo, hi) if hi > lo else Normalize(lo - 0.1, hi + 0.1)


def envelope_colour(norm, e):
    return DENSITY_CMAP(norm(e["dens"])) if np.isfinite(e["dens"]) else NO_DENSITY


def group_means(e):
    lv = sorted(set(np.round(e["x"], 4)))
    grp = [e["y"][np.isclose(np.round(e["x"], 4), v)] for v in lv]
    return (np.array(lv), np.array([g.mean() for g in grp]),
            np.array([g.std(ddof=1) if len(g) > 1 else 0.0 for g in grp]))


def density_coloured(s, colour):
    st = {k: v for k, v in marker_style(s).items() if k != "marker"}
    st["markeredgecolor" if s["condition"] == "vacuum" else "markerfacecolor"] = colour
    return st


def add_density_colourbar(fig, ax, norm, grey_note=False):
    cb = fig.colorbar(ScalarMappable(norm=norm, cmap=DENSITY_CMAP), ax=ax, pad=0.02, fraction=0.045)
    cb.set_label(r"Density ($\rho$, g/cm$^3$)" + ("   (grey: not reported)" if grey_note else ""))
    cb.outline.set_linewidth(0.8)


def draw_envelope(ax, s, e, colour, x_lo, x_hi, log=False):
    """One envelope: fit line plus mean +/- SD at each load, or, for a source
    with reported parameters only, the line alone over its stated range."""
    xl = np.geomspace(x_lo, x_hi, 60) if log else np.linspace(x_lo, x_hi, 40)
    yl = e["c"] + e["b"] * xl
    if log:
        xl, yl = xl[yl > 0], yl[yl > 0]
    ax.plot(xl, yl, color=colour, linestyle=s["line"], linewidth=1.3, zorder=2)
    top = float(yl.max()) if len(yl) else 0.0
    if e["x"] is not None:
        xs, means, sds = group_means(e)
        keep = (xs > 0) & (means > 0) if log else np.ones(len(xs), bool)
        ax.errorbar(xs[keep], means[keep], yerr=sds[keep], fmt=s["marker"], markersize=5.2,
                    linestyle="none", ecolor="#333333", elinewidth=0.7, capsize=2.5, capthick=0.7,
                    zorder=3, **density_coloured(s, colour))
        if keep.any():
            top = max(top, float((means[keep] + sds[keep]).max()))
    return top


def drawable(s, e):
    return np.isfinite(e["c"]) and (e["x"] is not None or s.get("stress_range"))


def plot_envelopes(sources, env):
    norm = density_norm(sources, env)
    # the stress window is this study's; a source tested entirely far above it
    # would squash everything else into the corner, so it is left to the log-log figure
    xmax = own_stress_limit(sources, env)
    shown = []
    for s in sources:
        span = stress_span(s, env)
        if not span or not any(drawable(s, e) for e in env[s["key"]]):
            continue
        if xmax is None or span[0] <= xmax:
            shown.append((s, span))
    fig, ax = plt.subplots(figsize=(7.6, 5.6))
    top = 0.0
    for s, span in shown:
        for e in env[s["key"]]:
            if drawable(s, e):
                x_lo = 0.0 if e["x"] is not None else span[0]
                x_hi = (e["x"].max() * 1.08) if e["x"] is not None else span[1]
                top = max(top, draw_envelope(ax, s, e, envelope_colour(norm, e), x_lo, x_hi))
    pe.set_title(ax, "Direct shear failure envelopes: this study and literature (LHS-1)")
    ax.set_xlabel(r"Normal Stress ($\sigma_n$, kPa)")
    ax.set_ylabel(r"Peak Shear Stress ($\tau_f$, kPa)")
    ax.set_xlim(left=0, right=xmax)
    ax.set_ylim(0, top * 1.08)
    pe.finish_axes(ax)
    ax.legend(handles=source_handles([s for s, _ in shown]), loc="upper left",
              handlelength=3.2, handletextpad=0.6, borderpad=0.55, fontsize=8.4)
    tag_legend(ax, [s for s, _ in shown], params_note)
    add_density_colourbar(fig, ax, norm)
    pe.save(fig, PREFIX, "failure_envelopes")
    plt.close(fig)


# ── figure 1b: every source, log-log, whatever its stress range ─────────────
def plot_envelopes_log(sources, env):
    norm = density_norm(sources, env)
    fig, ax = plt.subplots(figsize=(8.2, 6.0))
    lo, hi, drawn, grey = np.inf, 0.0, [], False
    for s in sources:
        span = stress_span(s, env)
        es = [e for e in env[s["key"]] if drawable(s, e)]
        if not span or not es:
            continue
        drawn.append(s)
        for e in es:
            if e["x"] is not None:
                xs = e["x"][e["x"] > 0]
                x_lo, x_hi = xs.min() * 0.9, xs.max() * 1.1
            else:
                x_lo, x_hi = max(span[0], 1e-3), span[1]
            grey |= not np.isfinite(e["dens"])
            top = draw_envelope(ax, s, e, envelope_colour(norm, e), x_lo, x_hi, log=True)
            y_lo = e["c"] + e["b"] * x_lo
            lo = min(lo, x_lo, y_lo if y_lo > 0 else x_lo)
            hi = max(hi, x_hi, top)
    ax.set_xscale("log")
    ax.set_yscale("log")
    lim = (10 ** np.floor(np.log10(lo)), 10 ** np.ceil(np.log10(hi)))
    ax.set_xlim(*lim)
    ax.set_ylim(*lim)
    # tan(phi) = 1 reference: on equal log axes a 45 deg envelope with no cohesion
    ax.plot(lim, lim, color="#999999", linewidth=0.8, linestyle=(0, (2, 2)), zorder=1)
    ax.text(lim[0] * 3.2, lim[0] * 2.2, r"$\tau = \sigma_n$", color="#777777",
            fontsize=9, ha="left", va="top")
    for side in ("top", "right", "bottom", "left"):
        ax.spines[side].set_visible(True)
        ax.spines[side].set_linewidth(1.0)
    ax.grid(True, which="major", color="#C8C8C8", linewidth=0.6)
    ax.grid(True, which="minor", color="#EBEBEB", linewidth=0.45)
    ax.set_axisbelow(True)
    pe.set_title(ax, "Failure envelopes across stress ranges (all sources, log scale)")
    ax.set_xlabel(r"Normal Stress ($\sigma_n$, kPa)")
    ax.set_ylabel(r"Peak Shear Stress ($\tau_f$, kPa)")
    ax.legend(handles=source_handles(drawn), loc="upper left",
              handlelength=3.2, handletextpad=0.6, borderpad=0.55, fontsize=7.8)
    tag_legend(ax, drawn, params_note)
    add_density_colourbar(fig, ax, norm, grey_note=grey)
    pe.save(fig, PREFIX, "failure_envelopes_log")
    plt.close(fig)


# ── labels written along the fitted curves ─────────────────────────────────
def curve_label(s):
    """Short name for a curve: 'Dotson et al. (2024), vacuum' -> 'Dotson 2024, vacuum'."""
    return re.sub(r" et al\. \((\d{4})\)", r" \1", s["label"])


def _in_rect(p, centre, ang, w, h):
    """Which display points p fall inside a w x h box centred at centre, rotated by ang."""
    d = np.atleast_2d(p) - centre
    u = d[:, 0] * np.cos(ang) + d[:, 1] * np.sin(ang)
    v = -d[:, 0] * np.sin(ang) + d[:, 1] * np.cos(ang)
    return (np.abs(u) < w / 2) & (np.abs(v) < h / 2)


def _rect_samples(centre, ang, w, h):
    uu, vv = np.meshgrid(np.linspace(-w / 2, w / 2, 7), np.linspace(-h / 2, h / 2, 3))
    u, v = uu.ravel(), vv.ravel()
    return np.column_stack([centre[0] + u * np.cos(ang) - v * np.sin(ang),
                            centre[1] + u * np.sin(ang) + v * np.cos(ang)])


def label_curves(fig, ax, curves, points, fontsize=8.6, gap=5.0):
    """Write each fit's name along its curve, rotated to follow it. Spots along
    every curve are scored against every curve, the data points and their error
    bars, the legend and the labels already placed; the clearest wins, leaning
    toward the upper end of the curve and the side above it. Where the curves
    run too close together for a label to sit beside its own, it is moved out
    into clear space, where its colour says whose it is. A curve with no clear
    spot at all is left unlabelled rather than written over something."""
    fig.canvas.draw()
    r = fig.canvas.get_renderer()
    to_disp = ax.transData
    ax_box = ax.get_window_extent(r)
    legend = ax.get_legend()
    leg_box = legend.get_window_extent(r) if legend else None
    disp = [to_disp.transform(np.column_stack([xs, ys])) for _, xs, ys in curves]
    pts = to_disp.transform(np.vstack(points)) if points else np.empty((0, 2))
    placed = []
    # beside the curve first; further out only when nothing nearer is clear
    offsets = [(gap, 0.0), (2.5 * gap, 2.0), (5 * gap, 5.0), (8 * gap, 6.0), (11 * gap, 7.0)]
    for i, (s, xs, ys) in enumerate(curves):
        text = curve_label(s)
        probe = ax.text(0, 0, text, fontsize=fontsize)
        bb = probe.get_window_extent(r)
        probe.remove()
        w, h = bb.width + 4, bb.height + 2
        # run the curve on past each end along its tangent: a label may sit
        # just beyond where the fit stops, as in published plots
        c = disp[i]
        ext = np.linspace(0, 0.6 * w, 16)[1:, None]
        t0 = (c[0] - c[1]) / np.hypot(*(c[0] - c[1]))
        t1 = (c[-1] - c[-2]) / np.hypot(*(c[-1] - c[-2]))
        c = np.vstack([(c[0] + ext * t0)[::-1], c, c[-1] + ext * t1])
        arc = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(c, axis=0).T))])
        a0, span = arc[len(ext)], arc[-len(ext) - 1] - arc[len(ext)]
        best = None
        for k in range(len(c)):
            j0 = np.searchsorted(arc, arc[k] - w / 2)
            j1 = np.searchsorted(arc, arc[k] + w / 2)
            if arc[k] - w / 2 < 0 or j1 >= len(c):
                continue                                  # label longer than what's left
            ang = np.arctan2(*(c[j1] - c[j0])[::-1])
            normal = np.array([-np.sin(ang), np.cos(ang)])
            for side, (off, far) in ((sd, o) for o in offsets for sd in (1, -1)):
                centre = c[k] + side * normal * (off + h / 2)
                box = _rect_samples(centre, ang, w, h)
                if not ((box[:, 0] > ax_box.x0 + 3) & (box[:, 0] < ax_box.x1 - 3)
                        & (box[:, 1] > ax_box.y0 + 3) & (box[:, 1] < ax_box.y1 - 3)).all():
                    continue
                if leg_box is not None and ((box[:, 0] > leg_box.x0) & (box[:, 0] < leg_box.x1)
                                             & (box[:, 1] > leg_box.y0) & (box[:, 1] < leg_box.y1)).any():
                    continue
                if any(_in_rect(box, *q).any() or _in_rect(_rect_samples(*q), centre, ang, w, h).any()
                       for q in placed):
                    continue
                hits = sum(_in_rect(d, centre, ang, w + 6, h + 6).sum() for d in disp)
                hits += 5 * _in_rect(pts, centre, ang, w + 14, h + 14).sum()
                score = (10 * hits + 3 * abs((arc[k] - a0) / span - 0.8) + (0 if side > 0 else 0.5) + far)
                if best is None or score < best[0]:
                    best = (score, centre, ang)
        if best is None or best[0] >= 10:
            continue                                      # nowhere clear of the lines and points
        _, centre, ang = best
        placed.append((centre, ang, w, h))
        x, y = to_disp.inverted().transform(centre)
        ax.text(x, y, text, rotation=np.degrees(ang), rotation_mode="anchor",
                ha="center", va="center", fontsize=fontsize, color=s["colour"], zorder=2.5,
                path_effects=[patheffects.withStroke(linewidth=3, foreground="white")])


# ── figures 2 and 3: parameter vs density ──────────────────────────────────
def density_envelopes(s, env, coh, xmax):
    """Envelopes of a source that can go on a density axis, and why it can't."""
    es = [e for e in env[s["key"]] if np.isfinite(e["dens"])]
    if not es:
        return [], "density not reported"
    if coh and s.get("zero_intercept"):
        return [], None         # c fixed at 0 by the authors: nothing to plot or list
    span = stress_span(s, env)
    if coh and xmax and span and span[0] > xmax:
        # an intercept extrapolated from 25-100 kPa is not comparable with one
        # measured below 1 kPa: envelopes curve over that range
        return [], "tested at %.3g-%.3g kPa; intercept not comparable" % span
    if coh:
        es = [e for e in es if np.isfinite(e["c"])]
    return es, None


def cohesion_fit(s, es):
    """(A text, B text, A, B, published) of c = A exp(B rho) in Pa for a source:
    the paper's own equation where its file gives one, else a least-squares fit
    to the plotted points. None if there is neither."""
    if s.get("cohesion_fit"):
        a, b = s["cohesion_fit"]
        return a, b, float(a), float(b), True
    v = np.array([e["c"] for e in es]) * 1000.0
    if len(es) < 2 or not (v > 0).all():
        return None
    B, lnA = np.polyfit([e["dens"] for e in es], np.log(v), 1)
    return "%.3g" % np.exp(lnA), "%.3f" % B, float(np.exp(lnA)), float(B), False


def plot_parameter(sources, env, which):
    coh = which == "cohesion"
    # every legend entry, equation and curve label says ambient or vacuum, and
    # the line style follows the condition rather than the source
    sources = [dict(s, label=condition_label(s), line=condition_line(s)) for s in sources]
    xmax = own_stress_limit(sources, env)

    def usable(s):
        return density_envelopes(s, env, coh, xmax)

    eq_lines, fits = [], []         # the panel lists only what is plotted
    for s in sources:
        es, _ = usable(s)
        if len(es) >= 2:
            d = np.array([e["dens"] for e in es])
            if coh:
                fit = cohesion_fit(s, es)
                if fit:
                    fits.append((s, d, lambda x, A=fit[2], B=fit[3]: A * np.exp(B * x)))
                    eq_lines.append(r"%s:   $c\,(\rho)$ = %s $e^{%s\rho}$ Pa%s"
                                    % (s["label"], fit[0], fit[1], "   (as published)" if fit[4]
                                       else "   (Only two values, exact fit)" if len(d) < 3 else ""))
            else:
                v = np.array([e["phi"] for e in es])
                b, a = np.polyfit(d, v, 1)
                fits.append((s, d, lambda x, a=a, b=b: a + b * x))
                eq_lines.append(r"%s:   $\varphi\,(\rho)$ = %.1f + %.1f$\rho$ deg%s"
                                % (s["label"], a, b, "   (Only two values, exact fit)" if len(d) < 3 else ""))

    fig, ax, axeq = pe.figure_with_equation_panel(max(len(eq_lines), 1), width=7.4)
    top, lo, hi = 0.0, np.inf, -np.inf
    curves, points = [], []
    for s, d, f in fits:
        xs = np.linspace(d.min() - 0.03, d.max() + 0.03, 150)
        ax.plot(xs, f(xs), color=s["colour"], linestyle=s["line"], linewidth=1.3, zorder=2)
        curves.append((s, xs, f(xs)))
        top = max(top, float(f(xs).max()))
    for s in sources:
        es, _ = usable(s)
        if not es:
            continue
        d = np.array([e["dens"] for e in es])
        if coh:
            v = np.array([e["c"] for e in es]) * 1000.0
            err = np.array([e["se_c"] for e in es]) * 1000.0
        else:
            v = np.array([e["phi"] for e in es], float)
            err = np.array([e["se_phi"] for e in es], float)
        err = np.where(np.isfinite(err), err, 0.0)
        # a pooled source's density is a spread, not a set value: show it
        xerr = None
        if s.get("pool"):
            xerr = np.clip(np.array([[e["dens"] - e["rho_spread"][0] for e in es],
                                     [e["rho_spread"][1] - e["dens"] for e in es]]), 0, None)
        ax.errorbar(d, v, yerr=err, xerr=xerr, fmt=s["marker"], markersize=6.2, linestyle="none",
                    ecolor="black", elinewidth=0.8, capsize=3, capthick=0.8, zorder=3,
                    label=legend_label(s), **{k: val for k, val in marker_style(s).items() if k != "marker"})
        lo, hi = min(lo, d.min()), max(hi, d.max())
        top = max(top, float(np.nanmax(v + err)))
        # the error bars too, so a curve label is not written across one
        for t in np.linspace(-1, 1, 9):
            points.append(np.column_stack([d, v + t * err]))

    if coh:
        pe.set_title(ax, "Cohesion vs density: this study and literature (LHS-1)")
        ax.set_ylabel(r"Cohesion ($c$, Pa)")
    else:
        pe.set_title(ax, "Internal friction angle vs density: this study and literature (LHS-1)")
        ax.set_ylabel(r"Internal Friction Angle ($\varphi$, deg)")
    ax.set_ylim(0, top * 1.55)
    ax.set_xlabel(r"Density ($\rho$, g/cm$^3$)")
    ax.set_xlim(lo - 0.1, hi + 0.1)
    pe.marker_only_legend(ax, loc="upper left", handletextpad=0.5, borderpad=0.55, fontsize=8.2,
                          ncol=2, columnspacing=1.0)
    tag_legend(ax, sources)
    pe.finish_axes(ax)
    pe.fill_equation_panel(axeq, eq_lines or ["No source has envelopes at two or more densities"])
    label_curves(fig, ax, curves, points)
    pe.save(fig, PREFIX, "cohesion_vs_density" if coh else "friction_vs_density")
    plt.close(fig)


def fmt(v, spec):
    return spec % v if v is not None and np.isfinite(v) else ""


def pressure_text(p):
    if not p:
        return ""
    lo, hi, atm = p
    if atm:
        return "atmospheric"
    return "%g" % lo if lo == hi else "%g-%g" % (lo, hi)


def write_summary(sources, env):
    out = os.path.join(HERE, PREFIX, "%s_summary.csv" % PREFIX)
    with open(out, "w", encoding="utf-8", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["Source", "Simulant", "Condition", "Data", "Density (g/cm3)",
                    "Density range (g/cm3)", "Tests", "Normal stress range (kPa)",
                    "Cohesion c (Pa)", "c Std Error (Pa)", "Friction Angle phi (deg)",
                    "phi Std Error (deg)", "R2", "Pressure (mbar)", "Moisture", "Density note"])
        for s in sources:
            span = stress_span(s, env)
            for e in env[s["key"]]:
                lo_, hi_ = e["rho_spread"]
                w.writerow([s["label"], s["simulant"], s["condition"],
                            "reported c, phi" if s["kind"] == "parameters" else "fitted to tests",
                            fmt(e["dens"], "%.3f"),
                            ("%.3f-%.3f" % (lo_, hi_)) if np.isfinite(lo_) else "",
                            e["n"] or "", ("%g-%g" % span) if span else "",
                            fmt(e["c"] * 1000, "%.1f"), fmt(e["se_c"] * 1000, "%.1f"),
                            fmt(e["phi"], "%.2f"), fmt(e["se_phi"], "%.2f"), fmt(e["r2"], "%.4f"),
                            pressure_text(s.get("pressure")), s.get("moisture", ""),
                            s.get("density_note", "")])
    print("   wrote %s" % os.path.relpath(out, HERE).replace(os.sep, "/"))


# ── interactive explorer ──────────────────────────────────────────────────
def category(cond):
    cond = (cond or "").lower()
    if "vac" in cond or "uhv" in cond:
        return "vacuum"
    if "dr" in cond:
        return "dried"
    return "ambient"


def moisture_state(text):
    """Explorer filter group: 'measured' (a water content is given), 'dried'
    (dried or baked, content not given) or 'unknown'. Text that starts with
    "Not" ("Not reported (not baked)") is unknown, whatever follows."""
    t = (text or "").strip().lower()
    if re.search(r"\d\s*(wt|ppm|%)", t):
        return "measured"
    if not t or t.startswith("not"):
        return "unknown"
    if re.search(r"dried|\bdry\b|baked", t):
        return "dried"
    return "unknown"


def jnum(v):
    return float(v) if v is not None and np.isfinite(v) else None


def write_explorer(sources, env):
    limit = own_stress_limit(sources, env)
    out_src = []
    for s in sources:
        span = stress_span(s, env)
        envs = []
        for e in env[s["key"]]:
            pts = [] if e["x"] is None else [[round(float(a), 4), round(float(b), 4)] for a, b in zip(e["x"], e["y"])]
            lo, hi = e["rho_spread"]
            envs.append({"dens": jnum(e["dens"]), "rho_lo": jnum(lo), "rho_hi": jnum(hi), "n": e["n"],
                         "c": jnum(e["c"]), "se_c": jnum(e["se_c"]), "phi": jnum(e["phi"]),
                         "se_phi": jnum(e["se_phi"]), "r2": jnum(e["r2"]),
                         "sig_lo": jnum(s["stress_range"][0]) if s.get("stress_range") else None,
                         "sig_hi": jnum(s["stress_range"][1]) if s.get("stress_range") else None,
                         "pts": pts})
        out_src.append({
            "key": s["key"], "label": s["label"], "simulant": s["simulant"],
            "category": category(s["condition"]), "condition_detail": s.get("condition_detail", ""),
            "p_lo": jnum(s["pressure"][0]) if s.get("pressure") else None,
            "p_hi": jnum(s["pressure"][1]) if s.get("pressure") else None,
            "p_atm": bool(s.get("pressure") and s["pressure"][2]),
            "pressure_note": s.get("pressure_note", ""),
            "moisture": s.get("moisture", ""), "moisture_note": s.get("moisture_note", ""),
            "moisture_state": moisture_state(s.get("moisture")),
            "kind": s["kind"], "marker": s["marker"], "pool": bool(s.get("pool")),
            "density_known": bool(s.get("density_known", True)),
            "zero_intercept": bool(s.get("zero_intercept")),
            "stress_lo": jnum(span[0]) if span else None, "stress_hi": jnum(span[1]) if span else None,
            "high_stress": bool(span and limit and span[0] > limit),
            "n_tests": int(len(s["sig"])) if s["kind"] == "tests" else None,
            "origin": s.get("origin", ""), "notes": s.get("notes", ""), "density_note": s.get("density_note", ""),
            "envelopes": envs,
        })
    data = {"sources": out_src, "own_limit": limit, "generated": datetime.date.today().isoformat()}
    # JSON has no NaN: anything non-finite was mapped to null above
    template = open(os.path.join(HERE, "literature_explorer_template.html"), encoding="utf-8").read()
    out = os.path.join(HERE, PREFIX, "literature_explorer.html")
    with open(out, "w", encoding="utf-8") as fh:
        fh.write(template.replace("__DATA__", json.dumps(data, allow_nan=False)))
    print("   wrote %s" % os.path.relpath(out, HERE).replace(os.sep, "/"))


def main():
    pe.apply_style()
    sources = load_sources()
    env = {s["key"]: envelopes(s) for s in sources}
    print("Extended overlay: %d sources" % len(sources))
    for s in sources:
        print("   %-44s %-10s %2d envelope(s)  %s"
              % (s["label"], s["condition"], len(env[s["key"]]),
                 "reported parameters" if s["kind"] == "parameters" else "%d tests" % len(s["sig"])))
    plot_envelopes(sources, env)
    plot_envelopes_log(sources, env)
    plot_parameter(sources, env, "cohesion")
    plot_parameter(sources, env, "friction")
    write_summary(sources, env)
    write_explorer(sources, env)


if __name__ == "__main__":
    main()
