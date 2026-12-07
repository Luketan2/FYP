# Long-Fox / Exolith Lab direct shear data (UCF, 2021)

Four workbooks from the Exolith Lab direct shear template ("JLF" = Jared Long-Fox;
tests run by Catherine Millwater). Supplied 2026-09-25. Each workbook has a
*Data Collection* sheet (one row per test) and a *Data Analysis* sheet (linear
Mohr-Coulomb fit, uncertainties, residuals).

Setup common to all four: 103.43 cm2 shear area (~4 in square box), 656.8 cm3
sample volume (~63.5 mm tall), dead-weight normal loads of 1-7 N
(0.098-0.668 kPa), 5 repeats per load = 35 tests, shear force read to 0.1 N.
No vacuum or atmosphere is recorded (presumably ambient). Density is not a
controlled variable: it is computed per test from the sample mass.

| File | Simulant | Test date | Bulk density (g/cm3) | c (Pa) | phi (deg) | R2 |
|---|---|---|---|---|---|---|
| 20210927_JLF-CM_LHS-1_9_23.xlsx | LHS-1 (highlands) | 2021-09-23 | 1.27-1.36, mean 1.32 | 311 | 31.5 | 0.920 |
| 20210927_JLF-CM_LMS-1_8_24.xlsx | LMS-1 (mare) | 2021-08-24 | 1.57-1.79, mean 1.65 | 393 | 34.8 | 0.897 |
| 20211222_CM_LHS-1D.xlsx | LHS-1D (highlands dust) | 2021-12-22 | 0.73-0.84, mean 0.76 | 205 | 28.6 | 0.985 |
| 20211222_CM_LMS-1D.xlsx | LMS-1D (mare dust) | 2021-12-22 | 0.75-0.91, mean 0.78 | 172 | 21.8 | 0.941 |

c and phi above are the workbooks' own fits (reproduced independently from the
raw rows). The LMS-1 file name says 20210927 but its sheet records the test as
2021-08-24.

## Publications (filed alongside, 2026-09-25)

| File | Reference | What it adds |
|---|---|---|
| Millwater_2022_LPSC53_Direct_shear_LHS-1_LMS-1.pdf | Millwater, Long-Fox, Landsman, Metke, Britt (2022), 53rd LPSC, abstract #2038 | Publishes all four workbooks above (Table 3: c, phi, bulk density). No new data. |
| Long-Fox_2022_ASCE_EarthSpace_Geotechnical_LHS-1.pdf | Long-Fox, Lucas, Landsman, Millwater, Britt, Neal (2022), ASCE Earth & Space 2022 | Undried LHS-1 = the LHS-1 workbook (Fig. 3). **New: oven-dried LHS-1** (70 C, 24 h), Fig. 4 only: c = 0.299 +/- 0.018 kPa, phi = 31.67 +/- 2.36 deg; shear-box density not given (cylinder bulk density 1.58 g/cm3). Also specific gravity, min/bulk/max density (Table 1). |
| Long-Fox_2023_ASR_Geomechanical_properties_LHS-1_LMS-1.pdf | Long-Fox, Landsman, Easter, Millwater, Britt (2023), Advances in Space Research, doi:10.1016/j.asr.2023.02.034 | Peer-reviewed citation for the LHS-1 and LMS-1 workbooks (Fig. 7, 95% CIs: LHS-1 c = 0.311 +/- 0.027 kPa, phi = 31.49 +/- 3.67 deg at 1.32 g/cm3). Also min/bulk/max density, angle of repose, flow, abrasion. |
| Long-Fox_2021_SpaceResourcesWeek_Shear_LHS-1_LMS-1.pdf | Long-Fox, Landsman, Britt, Morales Gonzalez, Schultz (2021), Space Resources Week, Luxembourg | **Earlier LHS-1 series**: 25 tests, 1.391 g/cm3, c = 0.301 +/- 0.013 kPa, phi = 45.34 +/- 2.39 deg (and LMS-1). Markers overlap too much to digitise; used as reported parameters (long_fox_2021_LHS-1.csv). |

The oven-dried set is digitised into plotting/extended_overlay/sources/long_fox_2022_LHS-1_dried.csv
(method and density caveat in that file's header).
