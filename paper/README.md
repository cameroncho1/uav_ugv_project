# Final report materials

| Path | Content |
| --- | --- |
| [paper_draft.tex](paper_draft.tex) | Report draft with section owners |
| [outline.md](outline.md) | Table of contents, evidence sources, open issues |
| [formal_reasoning.md](formal_reasoning.md) | Formal claims, assumptions, and limits |
| [make_figures.py](make_figures.py) | Builds `figures/` and `tables/` from saved results |
| [results_preview.pdf](results_preview.pdf) | All generated figures and tables |
| [sim/](sim/) | Linux runners for the 2026-12-03 localization and live-detector runs |
| `data/` | Records from those runs |

Build figures and tables from the repository root (no ROS needed):

```bash
uv run --no-project --with "matplotlib>=3.8" --with numpy python paper/make_figures.py
```

Compile from this directory:

```bash
pdflatex results_preview.tex
pdflatex paper_draft.tex
```

Repeat the runs in Linux with a built workspace, from the repository root:

```bash
paper/sim/localization_runs.sh . /tmp/paper_localization
paper/sim/live_campaign.sh . /tmp/paper_live
```

The course template, rubric, compiled draft, and `student_ids.tex` are kept locally and are not tracked. The runs of 2026-12-03 use commit `5c33fa6` with the executable bit set on `demo_dashboard.py`.
