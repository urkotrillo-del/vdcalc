# vdcalc

A vehicle dynamics calculator, made as a learning exercise. You describe a car with your own data and the program
works out how it performs: 0-100 km/h, braking distances, top speed, cornering limits, g-g diagrams and the lap time
on a circuit, plus a "what if" study of how much each datum changes the lap time.

It is a calculator, not a validated simulator: the results are as good as the data, and some data (tyre friction
above all) are hard to know. The model is quasi-steady-state and point-mass, with longitudinal and lateral load
transfer, tyres whose grip can depend on the load, a friction ellipse and a perfect driver, so the lap time is a
lower bound of what a real driver would do. It is most useful for comparing: how the results move when one datum
changes.

## Using it

The page runs entirely in the browser: the Python core is loaded with [Pyodide](https://pyodide.org) inside a Web
Worker, and no data leaves your computer. It is published with GitHub Pages at
<https://urkotrillo-del.github.io/vdcalc/>.

Data files:

- **Car**: a JSON file (`data/examples/mx5_nd2.json` is the example; the page can save and load them).
- **Torque curve**: CSV with `rpm, torque_nm` (comment lines start with `#`).
- **Circuit**: CSV with `x_m, y_m[, z_m[, bank_deg]]`, the centre line in the order of travel; the first point is the
  finish line and the line closes by itself. `data/circuits/example_circuit.csv` is an invented example. The page
  draws it with its curvature, height and bank along the lap, and lets you choose the curvature smoothing (by default
  twice the distance between the points of the file).

## Working on it

```
python -m venv .venv
.venv\Scripts\activate
pip install -e ".[dev]"
python -m pytest
```

- `python scripts/serve.py` serves the page at <http://localhost:8010> and rebuilds the Python package on every
  reload, so a change in `src/` shows after reloading the page.
- `python scripts/quick_look.py` prints the main results of the example car and draws a few charts with matplotlib,
  without the browser.
- `scripts/build_web.py` packs `src/vdcalc` into `web/vdcalc.zip` and copies the examples; GitHub Actions runs it,
  after the tests, on every push to `main`.

Folders: `src/vdcalc` (the calculation), `web` (the page), `tests` (automatic checks), `data` (examples),
`scripts` (tools). `ROADMAP.md` lists what is pending and what was discarded.
