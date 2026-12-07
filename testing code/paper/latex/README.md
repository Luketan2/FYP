# LaTeX version of the final paper

LaTeX copy of `FINAL PAPER (8).pdf` (19 Oct 2026), laid out to match the Google Docs PDF:
A4, two columns, Times 10 pt on 13.2 pt, 11 pages.

| File | What it is |
|---|---|
| `main.tex` | The paper. Headings, captions and equations are written out as in the PDF. |
| `references.tex` | The 43 references. `\cite{key}` in `main.tex` prints `[n]` from the order here. |
| `figures/` | Figs 1–13 and Tables I–III, extracted from the PDF at full resolution. |
| `main.pdf` | The compiled result, for comparison. |

## Using it

- **Overleaf:** zip this folder, then New Project → Upload Project. The default compiler (pdfLaTeX) works.
- **Locally:** run `pdflatex main.tex` twice (the second run resolves citations).

## Things to know

- Moving a `\bibitem` in `references.tex` renumbers every citation in the text automatically.
  The legends in Figs 12 and 13 are images, so they do **not** update: regenerate them with
  `plotting/plot_overlay.py` after changing the `# ref:` lines in `plotting/extended_overlay/sources/`.
- In draft (8) those legends are one number behind: they show Long-Fox [38]/[39] and Millwater [40]
  (and Agarwal [37] in Fig 13), but the list now has Agarwal [38], Long-Fox [39]/[40], Millwater [41].
- Tables I–III are images, as they were in the Google Doc.
- Single figures and tables float (`[!htb]`): each sits at, or just after, the paragraph that
  mentions it, and text fills in around it, so columns don't get large blank gaps. Line breaks
  differ slightly from Google Docs because LaTeX sets text differently.
- In the Results, Figs 7+8 and 10+11 sit side by side across the full page width (as in Long-Fox
  et al. 2023), using `\figurepair{height}{fileL}{labelL}{captionL}{fileR}{labelR}{captionR}`.
  These go to the top of the next page, as full-width figures always do in two-column LaTeX.
- Blank bands were trimmed from the tops and bottoms of Fig 1, Fig 2 and Tables I–III (widths
  unchanged) to remove the extra space above them.
