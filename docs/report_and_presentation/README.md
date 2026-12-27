# Report and presentation (LaTeX)

- `report.tex`: report, Part I MTE415 and Part II MTE423
- `presentation.tex`: Beamer slides (metropolis theme), same two parts
- `figs/`: all figures; `figs.py` regenerates the simulation figures (Python, numpy/scipy/matplotlib)

## Compile
- **Overleaf:** upload the whole ZIP as a new project, set the compiler to **pdfLaTeX**, and set the main document to `report.tex` (or `presentation.tex`).
- **Locally (MiKTeX / TeX Live):** `pdflatex report.tex` twice (for the table of contents), and `pdflatex presentation.tex` twice.

## Still to add (shown in red in the PDFs)
Drop these files into `figs/` with exactly these names, and they appear automatically in place of the red boxes:

| File | Content |
|---|---|
| `gui.png` | Screenshot of `drawing_arm_gui` during a run |
| `photo_arm.jpg` | Photo of the arm on the board |
| `measured_wa.jpg` | Working area traced with the pen |
| `exp_paths.pdf` (or .png, then change the extension in the .tex) | Desired vs measured pen paths |
| `exp_step.pdf` | Measured step responses, disturbance, control signal |
| `labview_animation.png` | LabVIEW animation of the link |

Red `[ ]` values in the text: measured link lengths and ranges, counts/rev, identified R, Kt, J, b, Tc, u_max, ESP32 pins, final gains, experimental errors, submission date.
