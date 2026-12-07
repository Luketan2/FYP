"""Paper-size versions of the figures in the IEEE paper (Figs 7-13 of the
single-column layout), written to plotting/paper/ as fig7.png ... fig13.png.

The data, processing and plotting are the existing scripts' own
(plot_curves, plot_envelope, plot_overlay). Only the presentation changes:

  - each figure is drawn at about the size it is printed (3-3.5 in wide), so
    its text prints at 7-8 pt instead of being shrunk to ~3 pt
  - no outer frame and no title: the caption says what the figure shows
  - fixed margins in inches, so figures in the same row of the paper have the
    same outer size and their axes line up

Figs 14-15 are the ice-cemented runs (plot_icy), sized as a side-by-side pair.

    python plot_paper.py                every figure
    python plot_paper.py icy            just one group (curves, envelopes,
                                        literature or icy)
"""
import contextlib
import os
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import plot_envelope as pe
import plot_curves as pc
import plot_icy as pi
import plot_overlay as po

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "paper")

# (script prefix, figure name) -> file name in the paper
NAMES = {
    ("ambient", "force_vs_displacement_1.7gcm_0-1.4N"): "fig7.png",
    ("vacuum", "force_vs_displacement_1.7gcm_0-1.4N"): "fig8.png",
    ("combined", "failure_envelope"): "fig9.png",
    ("combined", "cohesion_vs_density"): "fig10.png",
    ("combined", "friction_vs_density"): "fig11.png",
    (po.PREFIX, "cohesion_vs_density"): "fig12.png",
    (po.PREFIX, "friction_vs_density"): "fig13.png",
    (pi.PREFIX, "force_vs_displacement"): "fig14.png",
    (pi.PREFIX, "strength_vs_moisture"): "fig15.png",
}

# margins in inches; the same for every figure so axes line up across a row
LEFT, RIGHT, TOP, BOTTOM = 0.44, 0.06, 0.06, 0.04
GAP = 0.46            # x tick labels and axis label, between plot and equation panel
LINE = 0.165          # one line of the equation panel

FONT = {"base": 7.5, "label": 8, "tick": 7, "legend": 6.5, "equation": 6.8, "curve_label": 6.5}

SUBLINE = 0.125       # label to equation, when each fit takes two lines
LINE_SCALE = 0.55     # plotted lines (fits, curves, error bars) relative to the scripts' widths
MARKER_SCALE = 0.65   # markers, likewise

size = {"width": 3.5, "height": 4.0, "split": False}     # set per figure group in main()


def paper_style():
    pe.apply_style()
    plt.rcParams.update({
        "font.size": FONT["base"],
        "axes.labelsize": FONT["label"],
        "xtick.labelsize": FONT["tick"],
        "ytick.labelsize": FONT["tick"],
        "legend.fontsize": FONT["legend"],
        "axes.linewidth": 0.8,
        "axes.labelpad": 2.0,          # axis label close to the tick labels
        "xtick.major.pad": 2.0,
        "ytick.major.pad": 2.0,
        "lines.markersize": 4.5,
    })


def figure_with_equation_panel(n_lines, width=None, plot_height=None):
    """As plot_envelope's, but every figure in a group has the same outer size:
    the plot takes whatever height the equation panel leaves."""
    w, h = size["width"], size["height"]
    if size["split"]:           # label on one line, equation on the next
        panel = 0.10 + LINE + n_lines * (LINE + SUBLINE)
    else:
        panel = 0.10 + LINE * (n_lines + 1)
    plot = h - TOP - GAP - panel - BOTTOM
    fig, (ax, axeq) = plt.subplots(
        2, 1, figsize=(w, h),
        gridspec_kw={"height_ratios": [plot, panel], "hspace": GAP / ((plot + panel) / 2.0)})
    fig.subplots_adjust(left=LEFT / w, right=1 - RIGHT / w, top=1 - TOP / h, bottom=BOTTOM / h)
    axeq.grid(False)
    axeq.set_xticks([])
    axeq.set_yticks([])
    for side in ("top", "right", "bottom", "left"):
        axeq.spines[side].set_visible(True)
        axeq.spines[side].set_linewidth(0.8)
    return fig, ax, axeq


def fill_equation_panel(axeq, lines, header="Fitted relationships"):
    renderer = axeq.figure.canvas.get_renderer()
    box = axeq.get_window_extent(renderer)
    edge = box.x1 - 4                                   # stay inside the box
    height_in = box.height / axeq.figure.dpi

    def at(y_in):                                       # inches down from the top -> axes fraction
        return 1 - (0.05 + y_in) / height_in

    def put(x, y_in, text, **kw):
        t = axeq.text(x, at(y_in), text, transform=axeq.transAxes, va="center", ha="left", **kw)
        # a line that still runs past the box is set a little smaller
        while t.get_window_extent(renderer).x1 > edge and t.get_fontsize() > 5.6:
            t.set_fontsize(t.get_fontsize() - 0.1)

    put(0.02, LINE / 2, header, fontsize=FONT["equation"] + 0.3, fontweight="bold")
    y = LINE / 2
    for text in lines:
        text = text.replace("(Only two values, exact fit)", "(two values, exact fit)")
        if size["split"]:
            label, _, equation = re.split(r"(:\s{2,})", text, maxsplit=1)
            put(0.04, y + LINE, label + ":", fontsize=FONT["equation"])
            put(0.10, y + LINE + SUBLINE, equation.strip(), fontsize=FONT["equation"])
            y += LINE + SUBLINE
        else:
            put(0.04, y + LINE, text, fontsize=FONT["equation"])
            y += LINE


_marker_only_legend = pe.marker_only_legend


def marker_only_legend(ax, **kw):
    kw.update(fontsize=FONT["legend"], borderpad=0.4, handletextpad=0.4, labelspacing=0.3)
    if "ncol" in kw:            # the literature legends: two columns don't fit 3.5 in
        kw.update(ncol=1)
        kw.pop("columnspacing", None)
    return _marker_only_legend(ax, **kw)


# extra room above the data, so the legend (top left) sits clear of it
HEADROOM = {"fig9.png": 1.2, "fig12.png": 1.1, "fig13.png": 1.3}


def label_groups(ax, groups, x_end, label_spacing=0.9, kind="force"):
    """plot_curves.label_groups at paper size: the load labels beside the curves."""
    span = x_end + 1.0
    gap, room = 0.034 * span, (0.22 if kind == "stress" else 0.19) * span
    levels = sorted([float(sum(r["y"][-1] for r in runs) / len(runs)), colour, normal]
                    for colour, normal, runs in groups)
    for lower, upper in zip(levels, levels[1:]):
        upper[0] = max(upper[0], lower[0] + label_spacing)
    for y, colour, normal in levels:
        ax.text(x_end + gap, y, pc.load_label(normal, kind), color=colour,
                fontsize=FONT["base"], fontweight="bold", ha="left", va="center", zorder=5)
    return x_end + gap + room


_label_curves = po.label_curves


def label_curves(fig, ax, curves, points, fontsize=None, gap=5.0):
    return _label_curves(fig, ax, curves, points, fontsize=FONT["curve_label"], gap=3.0)


def save(fig, prefix, name):
    key = (prefix, name)
    if key not in NAMES:
        return
    os.makedirs(OUT, exist_ok=True)
    out = os.path.join(OUT, NAMES[key])
    # the scripts' line widths suit their 7 in figures; at paper size they read heavy
    for ax in fig.axes:
        for line in ax.lines:
            line.set_linewidth(line.get_linewidth() * LINE_SCALE)
        for coll in ax.collections:
            coll.set_linewidth([w * LINE_SCALE for w in coll.get_linewidth()])
        # markers (data points, peaks, error-bar caps) and the legend's copies of them
        legend = ax.get_legend()
        handles = getattr(legend, "legend_handles", None) or getattr(legend, "legendHandles", []) if legend else []
        for line in list(ax.lines) + [h for h in handles if hasattr(h, "set_markersize")]:
            line.set_markersize(line.get_markersize() * MARKER_SCALE)
    if NAMES[key] in HEADROOM:
        ax = fig.axes[0]
        lo, hi = ax.get_ylim()
        ax.set_ylim(lo, hi * HEADROOM[NAMES[key]])
    fig.savefig(out, dpi=400)          # exact figure size, so a row's figures match
    print("   wrote %s  (%.2f x %.2f in)" % (os.path.relpath(out, HERE).replace(os.sep, "/"),
                                            *fig.get_size_inches()))


def patch():
    pe.frame_figure = lambda fig: None
    pe.set_title = lambda ax, text: None
    pe.figure_with_equation_panel = figure_with_equation_panel
    pe.fill_equation_panel = fill_equation_panel
    pe.marker_only_legend = marker_only_legend
    pe.save = save
    pc.label_groups = label_groups
    po.label_curves = label_curves


@contextlib.contextmanager
def curve_size(w, h):
    """plt.subplots at w x h in with the paper margins, for the curve figures
    (which have no equation panel)."""
    subplots = plt.subplots

    def sized(*a, **kw):
        fig, ax = subplots(*a, **dict(kw, figsize=(w, h)))
        fig.subplots_adjust(left=LEFT / w, right=1 - RIGHT / w, top=1 - TOP / h, bottom=0.40 / h)
        return fig, ax

    plt.subplots = sized
    try:
        yield
    finally:
        plt.subplots = subplots


def curves():
    """Figs 7-8: 1.7 g/cm3 at 0 N and 1.4 N, ambient and vacuum, labelled by force."""
    with curve_size(3.5, 2.45):
        for spec in pc.FIGURES:
            if (spec["prefix"], spec["name"]) in NAMES:
                print("%s  (%s)" % (spec["title"], spec["campaign"]))
                pc.plot_campaign(dict(spec, label="force"))


def envelopes():
    """Figs 9-11: the shared-range combined export, through plot_envelope's own selection."""
    size.update(width=2.75, height=3.9, split=False)
    ds = next(d for d in pe.DATASETS if d["prefix"] == "combined")
    path = os.path.join(HERE, ds["prefix"], ds["csv"])
    print("%s  (%s)" % (ds["title"], os.path.basename(path)))
    runs = pe.selected_runs(pe.read_sections(path).get("SHEAR STRESS VS NORMAL STRESS - SELECTED RUNS", []))
    pe.plot_envelope(runs, ds["title"], ds["prefix"])
    pe.plot_cohesion(pe.cohesion_groups(runs), ds["title"], ds["prefix"])
    pe.plot_friction(runs, ds["title"], ds["prefix"])


def literature():
    """Figs 12-13: this study against the literature."""
    size.update(width=3.5, height=4.2, split=False)
    sources = po.load_sources()
    env = {s["key"]: po.envelopes(s) for s in sources}
    print("Literature comparison  (%d sources)" % len(sources))
    po.plot_parameter(sources, env, "cohesion")
    po.plot_parameter(sources, env, "friction")


def icy():
    """Figs 14-15: the ice-cemented runs, curves and strength vs moisture content,
    both one size so they sit side by side."""
    w, h = 3.5, 3.0
    size.update(width=w, height=h, split=False)
    groups = pi.load_groups()
    print("Ice-cemented LHS-1, 0 N  (%d runs)" % sum(len(g["runs"]) for g in groups))
    with curve_size(w, h):
        pi.plot_curves(groups)
    pi.plot_strength(groups)


GROUPS = {"curves": curves, "envelopes": envelopes, "literature": literature, "icy": icy}


def main():
    patch()
    paper_style()
    for name in sys.argv[1:] or GROUPS:
        GROUPS[name]()


if __name__ == "__main__":
    main()
