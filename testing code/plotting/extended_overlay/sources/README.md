# Literature sources for the extended overlay

One CSV per paper. Drop it here and run `python plotting/plot_overlay.py`; it rebuilds the
static figures, the summary CSV and `../literature_explorer.html`.

## Test data (preferred)

```
# label: Author et al. (Year)        legend text
# simulant: LHS-1
# condition: ambient                 ambient | vacuum | dry | oven-dried  (sets the explorer's filter)
# condition_detail: 160 mTorr, not baked     pressure / drying / humidity, shown in the explorer
# pressure_mbar: atmospheric       test pressure in mbar: atmospheric | 0.21 | 0.21, 0.23 (a range)
# pressure_note: 160-170 mTorr      the pressure in the paper's own units, if not mbar
# moisture: 0.095 wt% adsorbed water     water content or drying treatment, short (table + card);
#                                   "Not reported" when the paper says nothing
# moisture_note: storage, humidity, how it was measured (explorer details)
# pool_densities: no                 yes = one envelope at the mean density (density measured, not set)
# density: unknown                   only if the paper gives none: leave the density column blank
# density_note: how the density was obtained, if not measured in the shear box
# intercept: zero                    only if the paper fixed c = 0, to reproduce its phi
# cohesion_fit: 0.4483, 4.4625      the paper's own c = A exp(B rho) in Pa, if it prints one:
#                                   drawn on the cohesion figure instead of a fit made here
# origin: Table 3 / Fig. 5 (digitised) / file
# notes: free text, may run onto more "#" lines
Density (g/cm3),Normal Stress (kPa),Shear Strength (kPa)
1.50,0.10,0.41
```

One row per test where the paper lists them; one row per mean otherwise.

## Reported c and phi only (no usable test points)

```
# type: parameters
# stress_range: 0.1-0.5              optional: draws the envelope over this range
Density (g/cm3),Cohesion (Pa),Cohesion Error (Pa),Friction Angle (deg),Friction Error (deg)
1.39,301,13,45.3,2.4
```

- Say in `origin` when values are digitised, and how.
- Optional `# colour: #hex` and `# marker: D` pin a source's static-figure style (otherwise
  styles follow file-name order).
- This study and Dotson's tabulated data are included automatically; they are not files here.
