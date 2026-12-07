"""Shear force vs displacement curves for one campaign, in the house figure style.

Each run is processed the way the Direct Shear GUI does it, so the curves match
what the GUI shows:
  0. stepper ripple    -- runs marked "# Stepper Ripple: yes" in their header have
                          the motor ripple taken out first by the GUI's comb notch
                          (6.25 cycles/mm at an 8 mm pitch, 6 harmonics, 6-cycle
                          window), when RIPPLE is on
  1. align to contact  -- baseline from the first 20 points, contact is the start
                          of the first 5 consecutive points above mean + 3 SD
                          (but at least CONTACT_FLOOR above the mean: this is the
                          one departure from the GUI, so a very quiet baseline
                          cannot trip on slow drift before the real contact),
                          displacement shifted so contact sits at 0 mm, and
                          anything before -1 mm dropped
  2. zero force        -- the first remaining force value is subtracted
  3. smoothing         -- Savitzky-Golay, 51 point window, cubic, when SMOOTH
                          is on (as in the GUI export the envelopes use);
                          process(path, smooth=False) skips it for one run
The peak is taken from the curve as plotted.

Colour identifies the normal force, labelled on the plot; replicates share it.

Usage:
    python plot_curves.py
"""
import glob
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.signal import savgol_filter

import plot_envelope as pe

HERE = os.path.dirname(os.path.abspath(__file__))
CAMPAIGNS = os.path.join(HERE, "..", "Data", "campaigns")

FIGURES = [
    {"campaign": "005_1.7gcm",
     "loads": ["0N", "1.4N", "3.1N"],
     "title": "Shear force vs displacement: LHS-1, 1.7 g/cm³, ambient",
     "prefix": "ambient",
     "name": "force_vs_displacement_1.7gcm"},
    # no 3.1 N runs under vacuum: 2.2 N is the highest load
    {"campaign": "012_1.7gcm_vac",
     "loads": ["0N", "1.4N", "2.2N"],
     "title": "Shear force vs displacement: LHS-1, 1.7 g/cm³, vacuum",
     "prefix": "vacuum",
     "name": "force_vs_displacement_1.7gcm"},
    # 1.7 g/cm3 at the two loads both conditions share, ambient and vacuum alike,
    # labelled by normal stress (the paper's Figs 7-8)
    {"campaign": "005_1.7gcm",
     "loads": ["0N", "1.4N"],
     "label": "stress",
     "title": "Shear force vs displacement: LHS-1, 1.7 g/cm³, ambient",
     "prefix": "ambient",
     "name": "force_vs_displacement_1.7gcm_0-1.4N"},
    {"campaign": "012_1.7gcm_vac",
     "loads": ["0N", "1.4N"],
     "label": "stress",
     "title": "Shear force vs displacement: LHS-1, 1.7 g/cm³, vacuum",
     "prefix": "vacuum",
     "name": "force_vs_displacement_1.7gcm_0-1.4N"},
    {"campaign": "006_1.5gcm",
     "loads": ["0N", "1.4N", "3.1N"],
     "title": "Shear force vs displacement: LHS-1, 1.5 g/cm³, ambient",
     "prefix": "ambient",
     "name": "force_vs_displacement_1.5gcm"},
    # no 3.1 N runs under vacuum; the 8 Sept 16:46 run at 1.4 N is tagged ambient
    # in the vacuum envelope export and left out of that fit, so it is left out here
    {"campaign": "011_1.5gcm_vac",
     "loads": ["0N", "1.4N", "2.2N"],
     "exclude": ["shear_test_08-09-2026_16-46-14.csv"],
     "title": "Shear force vs displacement: LHS-1, 1.5 g/cm³, vacuum",
     "prefix": "vacuum",
     "name": "force_vs_displacement_1.5gcm"},
]

# one colour per normal force, the same on every figure
LOAD_COLOURS = {"0N": pe.SERIES_COLOURS[0], "1.4N": pe.SERIES_COLOURS[1], "2.2N": pe.SERIES_COLOURS[3],
                "3.1N": pe.SERIES_COLOURS[2]}

BASELINE_PTS, SIGMA_K, CONFIRM_PTS = 20, 3.0, 5
CONTACT_FLOOR = 0.1     # N; moves 09-09-2026_12-07-50 (011, 0 N) ~1 mm to its real
                        # contact and every other run by under 0.04 mm
BOX_AREA_MM2 = 60 * 60
SMOOTH = True
SG_WINDOW, SG_POLY = 51, 3
RIPPLE = True
COMB_HARMONICS, COMB_CYCLES = 6, 6


def read_run(path):
    meta, xs, ys = {}, [], []
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                if ":" in line:
                    k, v = line[1:].split(":", 1)
                    meta[k.strip()] = v.strip().rstrip(",")
                continue
            parts = line.split(",")
            try:
                xs.append(float(parts[0]))
                ys.append(float(parts[1]))
            except (ValueError, IndexError):
                pass          # the column header row
    return np.array(xs), np.array(ys), meta


def run_time(path):
    """Sort key from the filename stamp shear_test_DD-MM-YYYY_HH-MM-SS, which
    does not sort chronologically as a string."""
    d, t = os.path.splitext(os.path.basename(path))[0].split("_")[2:4]
    dd, mm, yyyy = d.split("-")
    return yyyy + mm + dd + t


def _boxcar_reflect(v, L):
    """Centred moving average, reflect-padded so the ends keep their local mean."""
    n = len(v)
    half = min(max(1, L // 2), n - 1)
    w = 2 * half + 1
    padded = np.concatenate([v[half:0:-1], v, v[-2:-half - 2:-1]])
    c = np.concatenate([[0.0], np.cumsum(padded)])
    return (c[w:w + n] - c[:n]) / w


def comb_notch(x, y, pitch):
    """The GUI's stepper ripple removal: the ripple is locked to displacement at
    one cycle per 4 full steps (50 per leadscrew turn), so each harmonic of
    50/pitch cycles/mm is demodulated, its slowly varying amplitude averaged over
    whole cycles, rebuilt and subtracted."""
    n = len(y)
    f0 = 50.0 / pitch
    dx = (x[-1] - x[0]) / (n - 1)
    if n < 32 or not dx > 0:
        return y
    L = min(int(round(max(2, COMB_CYCLES) / (f0 * dx))), n - 1)
    if L < 4:
        return y
    harmonics = min(COMB_HARMONICS, max(1, int(1 / (2 * dx * f0))))   # stay below Nyquist
    work = y.astype(float).copy()
    for h in range(1, harmonics + 1):
        cw, sw = np.cos(2 * np.pi * f0 * h * x), np.sin(2 * np.pi * f0 * h * x)
        r = work - _boxcar_reflect(work, L)
        work -= 2 * (_boxcar_reflect(r * cw, L) * cw + _boxcar_reflect(r * sw, L) * sw)
    return work


def align_to_contact(x, y):
    base = y[:BASELINE_PTS]
    threshold = base.mean() + max(SIGMA_K * (base.std() or 1e-6), CONTACT_FLOOR)
    run = 0
    for i in range(BASELINE_PTS, len(y)):
        run = run + 1 if y[i] > threshold else 0
        if run >= CONFIRM_PTS:
            return x - x[i - CONFIRM_PTS + 1]
    return x - x[0]


def process(path, smooth=SMOOTH):
    return process_xy(*read_run(path), smooth=smooth)


def process_xy(x, y, meta, smooth=SMOOTH):
    """process() for a run already read in, e.g. one converted from raw counts."""
    ripple =RIPPLE and meta.get("Stepper Ripple", "").lower() in ("yes", "y", "true", "1")
    if ripple:
        pitch = 8.0
        for part in meta.get("Speed", "").split("|"):
            if "Pitch" in part:
                pitch = float(part.split(":")[1].split()[0])
        y = comb_notch(x, y, pitch)
    x = align_to_contact(x, y)
    keep = x >= -1
    x, y = x[keep], y[keep]
    y = y - y[0]
    if smooth:
        y = savgol_filter(y, SG_WINDOW, SG_POLY)
    k = int(np.argmax(y))
    return {"x": x, "y": y, "peak_x": x[k], "peak_y": y[k],
            "normal": float(meta.get("Normal Force", "nan").split()[0]), "ripple": ripple}


def trim_to_common_end(groups):
    """Cut any run that carries on past the rest back to the median end
    displacement of every run on the figure, so all curves stop together."""
    x_cut = float(np.median([r["x"][-1] for _, _, runs in groups for r in runs]))
    for _, _, runs in groups:
        for r in runs:
            keep = r["x"] <= x_cut
            r["x"], r["y"] = r["x"][keep], r["y"][keep]
    return x_cut


def load_label(normal, kind="force"):
    """"F_n = 1.4 N", or the normal stress on the 60 x 60 mm box, "σ_n = 0.39 kPa"."""
    if kind == "stress":
        return r"$\sigma_n$ = %.2f kPa" % (normal / BOX_AREA_MM2 * 1000)
    return "$F_n$ = %.1f N" % normal


def label_groups(ax, groups, x_end, label_spacing=0.9, kind="force"):
    """Label each normal force (or stress, kind="stress") in one column just right of where the curves
    end, level with that group's ends; labels closer than label_spacing (N) are
    pushed apart upward. Returns the right-hand edge the labels need. The gap and
    the room for the text scale with the displacement range, so the labels fit
    whatever the range."""
    span = x_end + 1.0
    gap, room = 0.034 * span, (0.22 if kind == "stress" else 0.17) * span
    levels = []
    for colour, normal, runs in groups:
        y = float(np.mean([r["y"][-1] for r in runs]))
        levels.append([y, colour, normal])
    levels.sort()
    for lower, upper in zip(levels, levels[1:]):
        upper[0] = max(upper[0], lower[0] + label_spacing)
    for y, colour, normal in levels:
        ax.text(x_end + gap, y, load_label(normal, kind), color=colour, fontsize=10.5,
                fontweight="bold", ha="left", va="center", zorder=5)
    return x_end + gap + room


def plot_campaign(fig_spec):
    fig, ax = plt.subplots(figsize=(7.0, 4.9))
    groups = []
    for load in fig_spec["loads"]:
        colour = LOAD_COLOURS[load]
        files = sorted(glob.glob(os.path.join(CAMPAIGNS, fig_spec["campaign"], load, "*.csv")),
                       key=run_time)
        files = [f for f in files if os.path.basename(f) not in fig_spec.get("exclude", [])]
        runs = [process(f) for f in files]
        groups.append((colour, runs[0]["normal"], runs))
        print("   %-5s %s" % (load, "  ".join("peak %.2f N at %.2f mm%s" % (r["peak_y"], r["peak_x"], " (ripple removed)" if r["ripple"] else "")
                                              for r in runs)))

    x_end = trim_to_common_end(groups)
    for colour, _, runs in groups:
        for r in runs:
            ax.plot(r["x"], r["y"], color=colour, linewidth=1.3, zorder=3)
            ax.plot(r["peak_x"], r["peak_y"], "o", color=colour, markeredgecolor="black",
                    markeredgewidth=0.8, markersize=6, zorder=4)

    right = label_groups(ax, groups, x_end, kind=fig_spec.get("label", "force"))
    ax.set_xlabel("Displacement (mm)")
    ax.set_ylabel("Shear Force (N)")
    ax.set_xlim(-1, right + 0.1)
    ax.set_ylim(bottom=min(0, ax.get_ylim()[0]))
    pe.finish_axes(ax)
    pe.set_title(ax, fig_spec["title"])
    pe.save(fig, fig_spec["prefix"], fig_spec["name"])
    plt.close(fig)


def main():
    pe.apply_style()
    for spec in FIGURES:
        print("%s  (%s)" % (spec["title"], spec["campaign"]))
        plot_campaign(spec)


if __name__ == "__main__":
    main()
