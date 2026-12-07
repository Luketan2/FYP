# Dotson et al. (2024), 55th LPSC, abstract #1726

Dotson, McNair, Cox, Dove, Britt, Metzger. "Geotechnical properties of lunar highlands regolith
simulant (LHS-1) under vacuum conditions". Filed 2026-09-25.

- LHS-1, 9 x 9 x 9 cm box, ASTM D3080, 160-170 mTorr, normal loads 0.1-6.7 N, density
  1.52-1.79 g/cm3 set by vibration. Samples not baked.
- Vacuum: c = 280-471 Pa, phi = 63-82 deg. Relative to atmosphere, c is 15-20% lower near
  1.52 g/cm3 and 60-70% lower at 1.79; phi is 44-50% higher.
- Also replots the LHS-1 atmosphere results of Dotson et al. (2023), and shows that the
  phi(rho) = 20.86 rho^2 - 33.932 rho + 38.93 fit is across all simulants in atmosphere.
- Digitised into plotting/extended_overlay/sources/dotson_2024_LHS-1_vacuum.csv and
  dotson_2023_LHS-1_published.csv. The tabulated Dotson data used elsewhere is
  plotting/dotson/dotson_data.csv.

# Dotson et al. (2023), Icarus (arXiv:2403.11029)

Dotson, Sanchez Valencia, Millwater, Easter, Long-Fox, Britt, Metzger. "Cohesion and shear
strength of compacted lunar and Martian regolith simulants". arXiv preprint of the Icarus
article, filed 2026-10-09.

- Source of the LHS-1 atmosphere results replotted in the 2024 abstract. Direct shear in
  atmosphere at normal stresses below 0.68 kPa, about five repeat tests per normal stress
  (Fig. 3), so the tabulated data (one row per stress) is a summary.
- Gives no table of c and phi per density. Stated exactly: c = 535.31 +/- 11.60 Pa at
  1.60 g/cm3. Table 4, LHS-1: A1 = 0.45 +/- 0.36, k = 4.46 +/- 0.40, R2 = 0.9914,
  uncompressed bulk density 1.32, maximum 1.80 g/cm3. Eq. 3 is the phi(rho) fit across all
  simulants.
- Checked 2026-10-09 against dotson_2023_LHS-1_published.csv: the digitised c and phi agree
  with Figs. 3, 4 and 6 here and Figs. 1 and 2 of the 2024 abstract.
- Below 1.4 g/cm3 this paper has no LHS-1 marker of its own. Near 1.32-1.33 its Figs. 4
  and 6 show "LHS-1 (Millwater et al., 2021)" (diamond: c about 311 Pa, phi about 31.5 deg)
  and LHS-1-25A (light green: c about 185 Pa, phi about 30 deg). An earlier version of this
  note called these LHS-1 points; that was wrong.
- The 2024 abstract's Fig. 2 nevertheless colours two points there as "LHS-1, Atmosphere
  (Dotson et al., 2023)": 1.321 g/cm3, 31.4 deg and 1.353 g/cm3, 30.0 deg. They are not in
  dotson_2023_LHS-1_published.csv: the first duplicates the Millwater value and the second
  has no counterpart in this paper (decided 2026-10-11; the file's header records it).
- The grey circles at 0.84, 0.95 and 1.19 g/cm3 in Fig. 6 are not LHS-1 either (LHS-1 is
  no looser than 1.32 g/cm3): they sit at the LHS-1D densities and are read here as the
  dried LHS-1D series, which the legend lists in orange. That reading is an inference.
