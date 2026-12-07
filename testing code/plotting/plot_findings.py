"""What controls the shear strength of LHS-1? Trend analysis across this study and
the literature, written out as an interactive findings page.

Every number on the page is computed here from the data:
  - this study: every run in the ambient and vacuum GUI exports (In Envelope = yes),
    plus the September chamber control (Data/campaigns/013_1.7gcm_ambient),
    reprocessed from the raw CSVs the way the GUI does (contact alignment, zero
    force, Savitzky-Golay 51/3) so the curves can be compared, and with each
    run's notes (start pressure, operator);
  - the literature: every source the extended overlay loads (plot_overlay.py).

Writes plotting/findings/lhs1_findings.html from plotting/findings_template.html.

Usage:  python plot_findings.py
"""
import datetime
import glob
import json
import os
import re

import numpy as np
from scipy import stats
from scipy.signal import savgol_filter

import plot_envelope as pe
import plot_curves as pc
import plot_overlay as po

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "..", "Data")
AREA_M2 = 0.06 * 0.06            # 60 x 60 mm box
H_ABOVE_M = 0.030                # 60 mm sample, shear plane at mid-height
G = 9.81
CURVE_STEP_MM = 0.05
# runs held out of the analysis
EXCLUDE = {
    "shear_test_11-09-2026_15-26-36.csv",   # lid-off control at 0.5 N: left out, the team is not confident in the run
}


# ── this study: runs, curve features, notes ─────────────────────────────────
def export_runs():
    out = []
    for cond in ("ambient", "vacuum"):
        path = os.path.join(HERE, cond, "envelope_%s.csv" % cond)
        for r in pe.read_sections(path)["SHEAR STRESS VS NORMAL STRESS - SELECTED RUNS"]:
            if r.get("In Envelope", "yes") != "yes":
                continue
            out.append({"path": os.path.join(DATA_DIR, r["Folder"], r["File"]), "condition": cond,
                        "density": float(r["Density (g/cm3)"]), "normal_N": float(r["Normal Force (N)"])})
    for f in glob.glob(os.path.join(DATA_DIR, "campaigns", "013_1.7gcm_ambient", "**", "*.csv"), recursive=True):
        if os.path.basename(f) in EXCLUDE:
            continue
        out.append({"path": f, "condition": "chamber", "density": 1.7, "normal_N": None})
    return out


def run_record(spec):
    x, y, meta = pc.read_run(spec["path"])
    x = pc.align_to_contact(x, y)
    keep = x >= -1
    x, y = x[keep], y[keep] - y[keep][0]
    ys = savgol_filter(y, 51, 3)
    k = int(np.argmax(ys))
    peak, travel = float(ys[k]), float(x[-1])
    resid = float(np.mean(ys[x >= travel - 0.5])) if travel >= x[k] + 1.0 else None
    grid = np.arange(0, travel, CURVE_STEP_MM)
    curve = np.interp(grid, x, ys) / peak

    notes = meta.get("Notes", "")
    op = (meta.get("Operator") or "").strip().lower()
    op = {"lt": "Luke", "luke": "Luke", "jordyn": "Jordyn", "shannen": "Shannen"}.get(op, None)
    m = re.search(r"(\d+(?:\.\d+)?)\s*m?bar", notes, re.I)
    p = float(m.group(1)) if m else (6.0 if re.search(r"(under|below) 6\s*mbar", notes) else None)
    if meta.get("Pressure Start"):          # from the run log; takes precedence over the notes
        p = float(meta["Pressure Start"].split()[0])
    normal = spec["normal_N"] if spec["normal_N"] is not None else float(meta["Normal Force"].split()[0])
    date = os.path.basename(spec["path"]).split("_")[2]
    return {"file": os.path.basename(spec["path"]), "condition": spec["condition"], "density": spec["density"],
            "date": "-".join(reversed(date.split("-"))), "operator": op, "p_start": p,
            "sigma": normal / AREA_M2 / 1000, "tau": peak / AREA_M2 / 1000,
            "disp_peak": float(x[k]), "travel": travel,
            "resid_ratio": resid / peak if resid is not None else None,
            "self_weight": spec["density"] * 1000 * G * H_ABOVE_M / 1000,
            "curve": [round(float(v), 3) for v in curve]}


def linfit(sig, tau):
    r = stats.linregress(sig, tau)
    return {"c": r.intercept, "se_c": r.intercept_stderr, "tan": r.slope, "se_tan": r.stderr,
            "phi": float(np.degrees(np.arctan(r.slope))), "r2": r.rvalue ** 2, "n": len(sig)}


def this_work_stats(runs):
    env = {}
    for cond in ("ambient", "vacuum"):
        for d in (1.4, 1.5, 1.7):
            g = [r for r in runs if r["condition"] == cond and r["density"] == d]
            if not g:
                continue
            s = np.array([r["sigma"] for r in g]); t = np.array([r["tau"] for r in g])
            sw = g[0]["self_weight"]
            env["%s_%.1f" % (cond, d)] = {"cond": cond, "density": d, "applied": linfit(s, t),
                                          "total": linfit(s + sw, t), "self_weight": sw,
                                          "cv": float(np.median([np.std(t[(np.round(s, 4) == v)], ddof=1) / np.mean(t[(np.round(s, 4) == v)])
                                                                 for v in np.unique(np.round(s, 4)) if (np.round(s, 4) == v).sum() > 1])),
                                          "disp_med": float(np.median([r["disp_peak"] for r in g])),
                                          "disp_q": [float(np.percentile([r["disp_peak"] for r in g], q)) for q in (25, 75)],
                                          "peak_at_end": float(np.mean([r["disp_peak"] > r["travel"] - 0.6 for r in g])),
                                          "resid_med": float(np.median([r["resid_ratio"] for r in g if r["resid_ratio"]]))
                                          if any(r["resid_ratio"] for r in g) else None}

    # vacuum vs ambient over the shared stress range (vacuum stops at 0.62 kPa)
    vac = {}
    for d in (1.5, 1.7):
        g = [r for r in runs if r["density"] == d and r["condition"] in ("ambient", "vacuum") and r["sigma"] <= 0.63]
        s = np.array([r["sigma"] for r in g]); t = np.array([r["tau"] for r in g])
        V = np.array([r["condition"] == "vacuum" for r in g], float)
        X = np.column_stack([np.ones_like(s), s, V, s * V])
        b = np.linalg.lstsq(X, t, rcond=None)[0]
        dof = len(t) - 4
        cov = np.linalg.inv(X.T @ X) * np.sum((t - X @ b) ** 2) / dof
        se = np.sqrt(np.diag(cov)); p = 2 * stats.t.sf(np.abs(b / se), dof)
        loads = []
        for v in np.unique(np.round(s, 4)):
            a = t[(np.round(s, 4) == v) & (V == 0)]; w = t[(np.round(s, 4) == v) & (V == 1)]
            loads.append({"sigma": float(v), "amb_mean": float(a.mean()), "amb_sd": float(a.std(ddof=1)),
                          "vac_mean": float(w.mean()), "vac_sd": float(w.std(ddof=1)),
                          "change": float(w.mean() / a.mean() - 1),
                          "p": float(stats.ttest_ind(a, w, equal_var=False).pvalue)})
        vac["%.1f" % d] = {"dc": b[2], "se_dc": se[2], "p_dc": p[2], "dtan": b[3], "se_dtan": se[3], "p_dtan": p[3],
                           "phi_amb": float(np.degrees(np.arctan(b[1]))), "phi_vac": float(np.degrees(np.arctan(b[1] + b[3]))),
                           "loads": loads}

    # within vacuum: residual from the run's own envelope against start pressure
    pr = []
    for r in runs:
        if r["condition"] == "vacuum" and r["p_start"] is not None:
            f = env["vacuum_%.1f" % r["density"]]["applied"]
            pr.append({"p": r["p_start"], "resid": r["tau"] - (f["c"] + f["tan"] * r["sigma"]), "density": r["density"]})
    sp = stats.spearmanr([q["p"] for q in pr], [q["resid"] for q in pr])
    return env, vac, {"points": pr, "rho": float(sp.correlation), "p": float(sp.pvalue), "n": len(pr)}


# ── literature ─────────────────────────────────────────────────────────────
def literature():
    sources = po.load_sources()
    envs, pts = [], []
    for s in sources:
        es = po.envelopes(s)
        span = po.stress_span(s, {s["key"]: es})
        for e in es:
            if not (np.isfinite(e["c"]) and np.isfinite(e["phi"])):
                continue
            envs.append({"source": s["label"], "key": s["key"], "cond": po.category(s["condition"]),
                         "simulant": s["simulant"], "density": float(e["dens"]) if np.isfinite(e["dens"]) else None,
                         "c": float(e["c"]) * 1000, "phi": float(e["phi"]), "kind": s["kind"],
                         "se_c": float(e["se_c"]) * 1000 if np.isfinite(e["se_c"]) else None,
                         "se_phi": float(e["se_phi"]) if np.isfinite(e["se_phi"]) else None,
                         "span": [float(span[0]), float(span[1])] if span else None})
        if s["kind"] == "tests" and s["simulant"] == "LHS-1":
            for rho, sg, ta in zip(s["rho"], s["sig"], s["tau"]):
                if sg > 0 and ta > 0:
                    pts.append({"source": s["label"], "cond": po.category(s["condition"]),
                                "density": float(rho) if np.isfinite(rho) else None, "sigma": float(sg), "tau": float(ta)})
    return envs, pts


def density_trend(envs):
    # undried LHS-1 at atmospheric pressure, fitted envelopes over comparable (< 1 kPa) stresses
    use = [e for e in envs if e["cond"] == "ambient" and e["simulant"] == "LHS-1" and e["density"]
           and e["span"] and e["span"][1] < 1.0]
    d = np.array([e["density"] for e in use])
    lc = stats.linregress(d, np.log([e["c"] for e in use]))
    lp = stats.linregress(d, [e["phi"] for e in use])
    return {"sources": sorted(set(e["source"] for e in use)), "n": len(use),
            "c_A": float(np.exp(lc.intercept)), "c_b": float(lc.slope), "c_r2": lc.rvalue ** 2, "c_p": lc.pvalue,
            "c_double": float(np.log(2) / lc.slope),
            "phi_a": float(lp.intercept), "phi_b": float(lp.slope), "phi_r2": lp.rvalue ** 2, "phi_p": lp.pvalue}


def curvature(pts):
    s = np.array([p["sigma"] for p in pts]); t = np.array([p["tau"] for p in pts])
    lr = stats.linregress(np.log10(s), np.log10(t))
    bands = []
    for lo, hi, name in ((0.05, 0.3, "below 0.3 kPa"), (0.3, 1.0, "0.3 to 1 kPa"), (1.0, 20.0, "1 to 20 kPa"), (20.0, 110.0, "20 to 100 kPa")):
        m = (s >= lo) & (s < hi)
        if m.sum():
            ratio = float(np.median(t[m] / s[m]))
            bands.append({"name": name, "lo": lo, "hi": hi, "n": int(m.sum()), "ratio": ratio,
                          "angle": float(np.degrees(np.arctan(ratio))),
                          "sources": sorted(set(p["source"] for p, k in zip(pts, m) if k))})
    return {"b": lr.slope, "se_b": lr.stderr, "A": 10 ** lr.intercept, "r2": lr.rvalue ** 2, "n": len(s),
            "n_sources": len(set(p["source"] for p in pts)), "bands": bands}


def to_jsonable(v):
    if isinstance(v, dict):
        return {k: to_jsonable(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [to_jsonable(x) for x in v]
    if isinstance(v, (np.floating, float)):
        return float(v) if np.isfinite(v) else None
    if isinstance(v, np.integer):
        return int(v)
    if isinstance(v, np.bool_):
        return bool(v)
    return v


def main():
    pe.apply_style()
    runs = [run_record(s) for s in export_runs()]
    env, vac, pressure = this_work_stats(runs)
    envs, pts = literature()
    data = {"generated": datetime.date.today().isoformat(), "runs": runs, "env": env, "vac": vac,
            "pressure": pressure, "lit": envs, "points": pts, "density": density_trend(envs),
            "curvature": curvature(pts), "curve_step": CURVE_STEP_MM, "h_above_mm": H_ABOVE_M * 1000}
    template = open(os.path.join(HERE, "findings_template.html"), encoding="utf-8").read()
    out_dir = os.path.join(HERE, "findings")
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, "lhs1_findings.html")
    page = template.replace("__DATA__", json.dumps(to_jsonable(data), allow_nan=False, separators=(",", ":")))
    # the template is page content only (the form an Artifact publish expects);
    # the local copy gets a document wrapper so it opens in standards mode
    with open(out, "w", encoding="utf-8") as fh:
        fh.write('<!doctype html>\n<html lang="en">\n<head>\n<meta charset="utf-8">\n'
                 '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">\n'
                 '</head>\n<body>\n' + page + '\n</body>\n</html>\n')
    print("%d runs, %d literature envelopes, %d literature test points" % (len(runs), len(envs), len(pts)))
    for k, e in env.items():
        print("   %-12s c %4.0f Pa (with self-weight %4.0f)  phi %4.1f  CV %4.1f%%  peak at %.2f mm"
              % (k, e["applied"]["c"] * 1000, e["total"]["c"] * 1000, e["applied"]["phi"], e["cv"] * 100, e["disp_med"]))
    print("   wrote %s" % os.path.relpath(out, HERE).replace(os.sep, "/"))


if __name__ == "__main__":
    main()
