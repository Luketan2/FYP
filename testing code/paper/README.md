# Final paper

"Development of tools to study the geotechnical properties of dry lunar regolith under
varying conditions" (title updated 19 Oct 2026: "lunar" added) (Levingston, Tan, Wedding, Nel, 2026).

Drop each new draft in this folder. The latest one is the one reviewed; older drafts
can stay here for comparison.

| File | What it is |
|---|---|
| `FINAL PAPER (7).pdf` | Latest draft, 19 Oct 2026 (reviewed 19 Oct) |

## Ground rules for feedback

Decisions the team has made. Feedback on the paper should follow them, not reopen them.

1. **Scope is 0–2.2 N applied normal load (0–0.62 kPa) for ambient and vacuum.**
   Vacuum testing stopped at 2.2 N, so the ambient results are cut to the same range to
   keep the two conditions comparable. The ambient 3.1 N tests are not in the paper.
   Quote numbers from the shared-range export, `plotting/combined/envelope_combined.csv`,
   not from the full-range ambient export.
2. **Don't raise the logged chamber pressure (2.2–6 mbar in the run headers) against the
   0.4–0.6 mbar in the paper.** The team has dealt with this.
3. **Don't raise the 1.7 g/cm³ ambient campaign (005, tested in May outside the lab).**
   The team has dealt with this.
4. **Blank tests:** the final rig was blank-tested and its sliding friction was negligible.
   The April 2026 blanks in `Data/campaigns/002_blanks` are from the old system and say
   nothing about the final rig.
5. **StealthChop / stepper ripple:** the ripple in some 1 Sept vacuum runs was a one-off
   EMI fault, not a StealthChop problem. Don't flag "vibrationless" or StealthChop on
   the strength of those runs. Those runs are marked `Stepper Ripple: yes` and the comb
   notch removes the ripple in processing.

## Reference numbers (shared 0–2.2 N range)

From `plotting/combined/envelope_combined.csv` through `plot_envelope.selected_runs`
(applied loads up to 2.2 N, `EXCLUDE_RUNS` left out): SG smoothing 51/3, contact alignment,
ripple removal on marked runs only. Errors are 1 SE. Table III, Figs 9–13 and these
numbers all come from the same selection.

| Condition | ρ (g/cm³) | c (Pa) | φ (deg) | Envelope R² |
|---|---|---|---|---|
| Ambient | 1.4 | 386.9 ± 20.2 | 28.67 | 0.897 |
| Ambient | 1.5 | 466.6 ± 18.4 | 42.25 | 0.971 |
| Ambient | 1.7 | 934.6 ± 31.8 | 62.54 | 0.981 |
| Vacuum | 1.5 | 436.2 ± 35.9 | 38.84 | 0.856 |
| Vacuum | 1.7 | 860.4 ± 80.4 | 47.00 | 0.714 |

Friction-angle SEs (delta method) for the rows above: 2.46, 1.54, 1.03, 3.46 and 5.72°.

Derived numbers: vacuum − ambient cohesion 30.4 ± 40.3 Pa (6.5%) at 1.5 and 74.1 ± 86.4 Pa
(7.9%) at 1.7; friction angle 3.4 ± 3.8° lower at 1.5 and 15.5 ± 5.8° (24.8%) lower at 1.7.
Ambient fits: c = 5.42 e^(3.016ρ) Pa (R² of ln c 0.983); φ = −126.1 + 111.3ρ (R² 0.994).
Envelope R²: ambient 0.897–0.981, vacuum 0.714 and 0.856.

Normal loads in the export are 0, 0.540, 1.393 and 2.246 N, so the top of the range is
2.246 N / 3600 mm² = 0.624 kPa. "0–0.62 kPa" is correct; "0–0.6 kPa" is a rounding of it.
Groups have 3 repeats except ambient 1.4 g/cm³ at 0.5 N and vacuum 1.5 g/cm³ at 0 N (4 each),
so "at least three", not "triplicate".

**Shear travel sensitivity check (18 Oct 2026, for a planned 5D paragraph; not yet settled).**
Sensitivity analysis only: nothing in the data or the paper's results is corrected; Table III
and the numbers above stay as reported. Record: `plotting/plot_truncation.py` writes
`plotting/truncation/truncation_sensitivity.pdf` (every run's curve and extensions, the hindcast,
the refits) plus `per_run.csv`, `hindcast.csv` and `sensitivity.csv`. Quote numbers from there.
Curves processed as in `plot_curves.process`. Travel after contact: ambient 1.4 mean 3.83 mm,
ambient 1.5 3.54 mm (one run 2.49), ambient 1.7 2.57; vacuum 1.5 4.98, vacuum 1.7 4.15.
Still rising (last-1 mm slope > 0.1 N/mm): ambient 1.4 9 of 13, ambient 1.5 3 of 12.
Hindcast (22 cases, 7 curves, 3 LHS-1): cut long runs at 2.5–3.8 mm, predict the peak to 6 mm.
The line extensions start from the end of a least-squares line over the last 1 mm (not the
last recorded point, which tested slightly worse). At 3.5–3.8 mm cuts the decaying slope (half
the straight-line rise) has bias −0.4%, mean error 2.7%; straight line +8.9%; offset hyperbola
−0.5% but 6.3% error.
Vacuum 1.5 g/cm³ runs are not extended (team decision 18 Oct: already sheared to ~5 mm);
ambient 1.4 and 1.5 are. Best estimate (decaying slope): ambient 1.4 c 391.0 ± 25.5 Pa,
φ 30.73 ± 2.98°; ambient 1.5 c 466.7 ± 19.3 Pa, φ 43.72 ± 1.54°; vacuum 1.5 and all 1.7
unchanged. 1.5 φ gap 4.9 ± 3.8° (reported 3.4 ± 3.8°); 4.0–6.9° across the three methods.
Affected peaks up to 12%; cohesion changes by at most 4 Pa.
Superseded figures (do not quote): 5.2° gap (vacuum 1.5 extended), 30.44°/44.12°/gap 5.6° and 28.97°/43.87°/gap 5.1°.

**Decided 17 Oct 2026:** `011_1.5gcm_vac/1.4N/shear_test_08-09-2026_16-46-14.csv` (in the
vacuum folder, tagged ambient) is excluded from every fit.

Draft (5) quoted full-range cohesion and friction values (e.g. 914.6 Pa and 63.76° at
1.7 g/cm³); draft (6) uses this table throughout. Check that every number in a new draft
comes from this table. Table III (`plotting/tables/mohr_coulomb_parameters.png`) is now computed
from the same selection.

## Citation conventions used in the paper

Numbering as of draft (7), 19 Oct 2026. Draft (7) renumbered most of the list: [18] Dotson thesis,
[19] Dotson (LPSC), [20] Long-Fox 2026 overview, [27] D3080, [28] D2216, [29] TMC5160 datasheet,
[30] Exolith data sheet, [31] Long-Fox 2023, [33] D4253, [37] Agarwal, [38] Long-Fox 2021,
[39] Long-Fox 2022, [40] Millwater, [41]–[43] Johnson 1972, Kleinhenz, Abbas. The literature
figure legends carry these numbers through `# ref:` lines in
`plotting/extended_overlay/sources/*.csv`, updated and regenerated 19 Oct: [2] Yin, [3] Dotson
(Icarus), [37] Agarwal, [19] Dotson (LPSC), [38] Long-Fox 2021, [39] Long-Fox 2022, [40] Millwater.
Update those lines and rerun `plot_overlay.py` whenever the references are renumbered.

- [3] Dotson et al. (2024), *Icarus* 411, 115943: the ambient cohesion and density work.
  Its arXiv manuscript is dated 2023, but cite it as 2024.
- [19] Dotson et al. (2024), 55th LPSC #1726: LHS-1 under vacuum (160–170 mTorr). It reports
  vacuum cohesion below ambient and vacuum friction angle above ambient. 160–170 mTorr is
  0.21–0.23 mbar, the same rough-vacuum regime as ours. From the Dotson fits in Figs 12–13:
  vacuum c ≈ 221 Pa (1.5) and 396 Pa (1.7), so ours is ≈2.0× and 2.2× theirs; their vacuum c
  is 39% and 55% below their ambient (ours 6.5% and 7.9%); vacuum φ ≈ 64.8° and 77.1°,
  26° and 30° above ours.
- [31] Long-Fox et al. (2023), *Adv. Space Res.*: LHS-1 properties and min/max density.
  (Table II's composition is cited to [30], the Exolith data sheet.)
- [8] Carrier, Olhoeft & Mendell (1991), *Lunar Sourcebook* Ch. 9. Checked 17 Oct 2026: p. 492
  gives best-estimate bulk density 1.50 ± 0.05 (0–15 cm), **1.58 ± 0.05 (0–30 cm)**,
  1.74 ± 0.05 (30–60 cm) and 1.66 ± 0.05 g/cm³ (0–60 cm), from Mitchell et al. (1974); this
  is the ρ used with Eq. (1). Table I's values (Moon mass, escape velocity) are **not** in
  this chapter, so Table I needs a different source.
- [29] TMC5160 datasheet (the paper cites Rev. 1.18, 2023; local copy is Rev. 1.17, May 2022; `testing code/tmc5160a_datasheet_rev1.17.pdf`)
  is the source for StealthChop2. Its wording: "StealthChop2™ for quiet operation and smooth
  motion" (p. 1) and "no-noise stand still, silent, and smooth performance" (p. 9).
- [1] Global Exploration Roadmap. The 2018 edition gives 14 agencies; the August 2024
  edition gives 27.
