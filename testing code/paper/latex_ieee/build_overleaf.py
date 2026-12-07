"""Rebuild the Overleaf packages in ../overleaf/ from the .tex files here.

For each version: a folder (main.tex + figures/) and a matching .zip for
Overleaf's New Project -> Upload Project.

    python build_overleaf.py
"""
import re
import shutil
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "overleaf"

for tex, name in (("main_side_by_side.tex", "paper_side_by_side"),
                  ("main_original.tex", "paper_original")):
    s = (HERE / tex).read_text(encoding="utf-8")
    figs = sorted(set(re.findall(r"figures/(fig\d+\.(?:png|jpg))", s)),
                  key=lambda f: int(re.search(r"\d+", f).group()))
    folder = OUT / name
    (folder / "figures").mkdir(parents=True, exist_ok=True)
    (folder / "main.tex").write_text(s, encoding="utf-8")
    for f in figs:
        shutil.copy2(HERE / "figures" / f, folder / "figures" / f)
    with zipfile.ZipFile(OUT / (name + ".zip"), "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("main.tex", s)
        for f in figs:
            z.write(HERE / "figures" / f, "figures/" + f)
    print("%s: main.tex + %d figures (folder and zip)" % (name, len(figs)))
